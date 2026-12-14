// netbridge-linkd - Linux host half of a netlink bridge.
//
// The daemon owns one physical link (UART or SPI slave), runs the protocol
// engine, and presents the received 802.3 frames on a TAP interface. It is
// normally started by the init script with a device from /etc/default/netbridge
// and keeps retrying when the device is absent, so boot order does not matter.

#include <cerrno>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>

#include <getopt.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "net/link_engine.h"
#include "net/log.h"
#include "net/spi_transport.h"
#include "net/tap_device.h"
#include "net/uart_transport.h"

namespace {

using netbridge::LinkEngine;
using netbridge::SpiTransport;
using netbridge::TapDevice;
using netbridge::Transport;
using netbridge::UartTransport;

constexpr uint32_t kBaudSettleMs = 15000u;
constexpr uint32_t kWifiRetryMs = 5000u;
constexpr uint32_t kStatsPeriodS = 0u;

volatile sig_atomic_t g_stop = 0;

void on_signal(int) { g_stop = 1; }

struct Options {
    std::string uart;
    std::string spi;
    std::string tap = "nb0";
    std::string mac;
    std::string wifi_file;
    uint32_t baud = 115200u;
    uint32_t spi_chunk = SpiTransport::kChunkBytes;
    uint32_t stats_period_s = kStatsPeriodS;
    int ready_gpio = -1;
    int mtu = 1500;
    bool upgrade = true;
    bool verbose = false;
};

struct App {
    TapDevice* tap = nullptr;
    LinkEngine* engine = nullptr;
    bool fixed_mac = false;
    uint32_t tap_drops = 0;
};

void usage()
{
    std::fprintf(stderr,
        "usage: netbridge-linkd (--uart PATH | --spi PATH) [options]\n"
        "  --uart PATH        UART device, e.g. /dev/ttyS0\n"
        "  --spi PATH         spidev device whose controller runs in slave mode\n"
        "  --spi-chunk N      bytes per chip-select frame (default %u)\n"
        "  --ready-gpio N     sysfs GPIO driving SPI READY (optional)\n"
        "  --baud N           initial line rate (default 115200)\n"
        "  --no-upgrade       stay at the initial rate\n"
        "  --tap NAME         TAP interface (default nb0)\n"
        "  --mac MAC          fixed MAC; default: adopt the bridge station address\n"
        "  --mtu N            TAP MTU (default 1500)\n"
        "  --wifi-file PATH   two-line ssid/password provisioning file (mode 600)\n"
        "  --stats SECONDS    log peer statistics periodically (0 = off)\n"
        "  -v, --verbose      log to stderr and enable debug output\n"
        "  -h, --help         show this text\n",
        static_cast<unsigned>(SpiTransport::kChunkBytes));
}

bool parse_mac(const char* text, uint8_t out[6]) noexcept
{
    unsigned v[6];
    if (std::sscanf(text, "%x:%x:%x:%x:%x:%x", &v[0], &v[1], &v[2],
                    &v[3], &v[4], &v[5]) != 6) {
        return false;
    }
    for (int i = 0; i < 6; ++i) {
        if (v[i] > 0xFFu) return false;
        out[i] = static_cast<uint8_t>(v[i]);
    }
    return true;
}

bool load_wifi_file(const std::string& path, std::string& ssid, std::string& pass)
{
    if (path.empty()) return false;

    struct stat st {};
    if (stat(path.c_str(), &st) != 0) {
        NB_LOGW("wifi: cannot stat %s: %s", path.c_str(), std::strerror(errno));
        return false;
    }
    if ((st.st_mode & 077) != 0) {
        NB_LOGW("wifi: %s is readable by group/others; chmod 600 it", path.c_str());
    }

    FILE* f = std::fopen(path.c_str(), "r");
    if (!f) {
        NB_LOGW("wifi: cannot open %s: %s", path.c_str(), std::strerror(errno));
        return false;
    }

    char line[256];
    std::string* dst[2] = {&ssid, &pass};
    int got = 0;
    while (got < 2 && std::fgets(line, sizeof line, f)) {
        size_t n = std::strlen(line);
        while (n > 0 && (line[n - 1] == '\n' || line[n - 1] == '\r')) line[--n] = '\0';
        if (n == 0 && got == 0) continue;   // skip a leading empty line
        dst[got]->assign(line);
        ++got;
    }
    std::fclose(f);

    if (got < 1 || ssid.size() > 32 || pass.size() > 64) {
        NB_LOGW("wifi: %s must hold an ssid line (up to 32 bytes) and a password line "
                "(up to 64 bytes)", path.c_str());
        ssid.clear();
        pass.clear();
        return false;
    }
    NB_LOGI("wifi: credentials loaded from %s", path.c_str());
    return true;
}

void wipe_string(std::string& s) noexcept
{
    volatile char* p = const_cast<volatile char*>(s.data());
    for (size_t i = 0; i < s.size(); ++i) p[i] = 0;
    s.clear();
}

void on_frame(const uint8_t* frame, uint32_t len, void* ctx) noexcept
{
    App* app = static_cast<App*>(ctx);
    if (!app || !app->tap || !app->tap->is_open()) return;
    if (!app->tap->write_frame(frame, len)) {
        ++app->tap_drops;
        if (app->tap_drops == 1 || app->tap_drops % 1000u == 0) {
            NB_LOGW("tap: %u frames dropped (kernel queue full)",
                    static_cast<unsigned>(app->tap_drops));
        }
    }
}

void on_wifi(bool up, void* ctx) noexcept
{
    App* app = static_cast<App*>(ctx);
    if (!app || !app->tap) return;
    if (!up || app->fixed_mac) return;
    // The AP only accepts the station address of the bridge, so the TAP adopts
    // it before the interface comes up.
    if (app->engine) app->tap->adopt_mac(app->engine->wifi_up().sta_mac);
}

void print_peer_logs(LinkEngine& engine)
{
    char text[LinkEngine::kPeerLogTextMax + 1];
    uint8_t level = 0;
    uint32_t len = 0;
    while (engine.pop_peer_log(level, text, LinkEngine::kPeerLogTextMax, len)) {
        text[len] = '\0';
        if (level <= 1)      NB_LOGD("bridge: %s", text);
        else if (level == 2) NB_LOGI("bridge: %s", text);
        else if (level == 3) NB_LOGW("bridge: %s", text);
        else                 NB_LOGE("bridge: %s", text);
    }
}

void log_stats(LinkEngine& engine)
{
    netlink::LinkStats st {};
    if (engine.stats(st) != netlink::Status::Ok) return;
    NB_LOGI("stats: peer fw %u frames %u crc %u tx_credit %u heap %u/%u; "
            "local rx %u tx %u crc %u drops %u/%u/%u",
            static_cast<unsigned>(engine.peer_version()),
            static_cast<unsigned>(st.frames), static_cast<unsigned>(st.crc_errors),
            static_cast<unsigned>(st.tx_credit),
            static_cast<unsigned>(st.heap_free), static_cast<unsigned>(st.heap_min_free),
            static_cast<unsigned>(engine.rx_frames()),
            static_cast<unsigned>(engine.tx_frames()),
            static_cast<unsigned>(engine.crc_errors()),
            static_cast<unsigned>(engine.credit_drops()),
            static_cast<unsigned>(engine.fifo_drops()),
            static_cast<unsigned>(engine.rx_dropped()));
}

} // namespace

int main(int argc, char** argv)
{
    Options opt;

    static const struct option kLong[] = {
        {"uart", required_argument, nullptr, 'u'},
        {"spi", required_argument, nullptr, 's'},
        {"spi-chunk", required_argument, nullptr, 'c'},
        {"ready-gpio", required_argument, nullptr, 'g'},
        {"baud", required_argument, nullptr, 'b'},
        {"no-upgrade", no_argument, nullptr, 'n'},
        {"tap", required_argument, nullptr, 't'},
        {"mac", required_argument, nullptr, 'm'},
        {"mtu", required_argument, nullptr, 'M'},
        {"wifi-file", required_argument, nullptr, 'w'},
        {"stats", required_argument, nullptr, 'S'},
        {"verbose", no_argument, nullptr, 'v'},
        {"help", no_argument, nullptr, 'h'},
        {nullptr, 0, nullptr, 0},
    };

    int c = 0;
    while ((c = getopt_long(argc, argv, "vhn", kLong, nullptr)) != -1) {
        switch (c) {
        case 'u': opt.uart = optarg; break;
        case 's': opt.spi = optarg; break;
        case 'c': opt.spi_chunk = static_cast<uint32_t>(std::strtoul(optarg, nullptr, 0)); break;
        case 'g': opt.ready_gpio = std::atoi(optarg); break;
        case 'b': opt.baud = static_cast<uint32_t>(std::strtoul(optarg, nullptr, 0)); break;
        case 'n': opt.upgrade = false; break;
        case 't': opt.tap = optarg; break;
        case 'm': opt.mac = optarg; break;
        case 'M': opt.mtu = std::atoi(optarg); break;
        case 'w': opt.wifi_file = optarg; break;
        case 'S': opt.stats_period_s = static_cast<uint32_t>(std::strtoul(optarg, nullptr, 0)); break;
        case 'v': opt.verbose = true; break;
        case 'h': usage(); return 0;
        default: usage(); return 2;
        }
    }

    if (opt.uart.empty() == opt.spi.empty()) {
        std::fprintf(stderr, "netbridge-linkd: pick exactly one of --uart or --spi\n");
        return 2;
    }
    if (opt.mtu < 576 || opt.mtu > 65521) {
        std::fprintf(stderr, "netbridge-linkd: MTU out of range\n");
        return 2;
    }
    if (!opt.mac.empty()) {
        uint8_t mac[6];
        if (!parse_mac(opt.mac.c_str(), mac)) {
            std::fprintf(stderr, "netbridge-linkd: bad MAC %s\n", opt.mac.c_str());
            return 2;
        }
    }
    if (opt.spi_chunk < 64 || opt.spi_chunk > 65536) {
        std::fprintf(stderr, "netbridge-linkd: chunk size out of range\n");
        return 2;
    }

    netbridge::log::open(opt.verbose, opt.verbose);

    struct sigaction sa {};
    sa.sa_handler = on_signal;
    sigemptyset(&sa.sa_mask);
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);

    std::string wifi_ssid;
    std::string wifi_pass;
    const bool have_wifi = load_wifi_file(opt.wifi_file, wifi_ssid, wifi_pass);

    std::unique_ptr<Transport> phy;
    if (!opt.uart.empty()) {
        phy = std::make_unique<UartTransport>(opt.uart, opt.baud);
    } else {
        phy = std::make_unique<SpiTransport>(opt.spi, opt.spi_chunk, opt.ready_gpio);
    }

    TapDevice tap(opt.tap, opt.mac, opt.mtu);
    App app;
    app.tap = &tap;
    app.fixed_mac = !opt.mac.empty();

    LinkEngine engine(*phy);
    app.engine = &engine;
    engine.set_wifi_cb(&on_wifi, &app);

    bool tap_warned = false;
    bool phy_warned = false;
    uint32_t wifi_retry_at = 0;
    bool wifi_sent = false;

    while (!g_stop) {
        if (!tap.is_open()) {
            if (!tap.open()) {
                if (!tap_warned) {
                    tap_warned = true;
                    NB_LOGW("waiting for /dev/net/tun and CAP_NET_ADMIN");
                }
                struct timespec ts {5, 0};
                nanosleep(&ts, nullptr);
                continue;
            }
            tap_warned = false;
        }

        if (!phy->open()) {
            if (!phy_warned) {
                phy_warned = true;
                NB_LOGW("waiting for the %s device", phy->name());
            }
            struct timespec ts {2, 0};
            nanosleep(&ts, nullptr);
            continue;
        }
        phy_warned = false;

        uint32_t mono = 0;
        {
            struct timespec ts {};
            clock_gettime(CLOCK_MONOTONIC, &ts);
            mono = static_cast<uint32_t>(static_cast<uint64_t>(ts.tv_sec) * 1000u +
                                         static_cast<uint64_t>(ts.tv_nsec) / 1000000u);
        }

        engine.init(mono, &on_frame, &app);
        wifi_sent = false;
        wifi_retry_at = mono;
        uint32_t ready_since = 0;
        uint32_t stats_at = mono;
        uint32_t settle_until = 0;
        uint32_t settle_crc = 0;
        uint32_t settle_over = 0;
        bool baud_tried = false;

        NB_LOGI("link started on %s", phy->name());

        while (!g_stop && phy->healthy()) {
            struct timespec ts {};
            clock_gettime(CLOCK_MONOTONIC, &ts);
            const uint32_t now_ms = static_cast<uint32_t>(
                static_cast<uint64_t>(ts.tv_sec) * 1000u +
                static_cast<uint64_t>(ts.tv_nsec) / 1000000u);

            if (!engine.poll()) break;

            if (engine.ready()) {
                for (;;) {
                    uint8_t frame[1600];
                    const int n = tap.read_frame(frame, sizeof frame);
                    if (n <= 0) {
                        if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
                            NB_LOGW("tap: read failed: %s", std::strerror(errno));
                        }
                        break;
                    }
                    if (n >= 14) (void)engine.send_data(frame, static_cast<uint32_t>(n));
                }
            }

            engine.tick(now_ms);
            print_peer_logs(engine);

            if (engine.ready()) {
                if (engine.take_peer_restart()) {
                    // The bridge rebooted without its RAM: hand it credentials again.
                    wifi_sent = false;
                    wifi_retry_at = now_ms;
                }

                if (have_wifi && !wifi_sent &&
                    static_cast<int32_t>(now_ms - wifi_retry_at) >= 0) {
                    const netlink::Status st =
                        engine.wifi_config(wifi_ssid.c_str(), wifi_pass.c_str(), true);
                    if (st == netlink::Status::Unsupported) {
                        NB_LOGW("bridge does not accept Wi-Fi config; leaving it unprovisioned");
                    } else if (st != netlink::Status::Ok) {
                        NB_LOGW("bridge rejected Wi-Fi config (%u)",
                                static_cast<unsigned>(st));
                        wifi_retry_at = now_ms + kWifiRetryMs;
                    } else {
                        wifi_sent = true;
                    }
                }

                if (ready_since == 0) {
                    ready_since = now_ms;
                    stats_at = now_ms;
                    baud_tried = false;
                } else if (opt.upgrade && !baud_tried && now_ms - ready_since >= 5000u) {
                    baud_tried = true;
                    if (engine.upgrade_baud()) {
                        settle_until = now_ms + kBaudSettleMs;
                        settle_crc = engine.crc_errors();
                        settle_over = engine.oversize();
                    }
                }

                if (settle_until != 0) {
                    const bool noisy = engine.crc_errors() != settle_crc ||
                                       engine.oversize() != settle_over;
                    if (noisy) {
                        NB_LOGW("baud tier unstable, stepping down");
                        settle_until = 0;
                        ready_since = 0;
                        engine.demote_baud();
                    } else if (now_ms >= settle_until) {
                        settle_until = 0;
                    }
                }

                if (opt.stats_period_s != 0 &&
                    now_ms - stats_at >= opt.stats_period_s * 1000u) {
                    stats_at = now_ms;
                    log_stats(engine);
                }
            } else {
                if (settle_until != 0) {
                    NB_LOGW("link dropped inside the baud settle window, stepping down");
                    settle_until = 0;
                    engine.demote_baud();
                }
                ready_since = 0;
                stats_at = now_ms;
            }

            ts = {0, 2000000};   // 2 ms
            nanosleep(&ts, nullptr);
        }

        if (g_stop) break;

        NB_LOGW("link stopped (%s), reopening", phy->name());
        phy->close();
        struct timespec ts {1, 0};
        nanosleep(&ts, nullptr);
    }

    wipe_string(wifi_pass);
    phy->close();
    tap.close();
    NB_LOGI("netbridge-linkd stopped");
    return 0;
}
