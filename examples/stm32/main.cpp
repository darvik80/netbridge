// Integration example for hosts/stm32.
//
// This file assumes the environment listed in README.md: the consumer's board
// drivers, kernel headers, log.h and lwIP 2.2 port. It is meant to be read
// together with the firmware's own main() and copied into it, not compiled on
// its own.
//
// BLE path (when the peer advertises kFeatureBle): host-driven GATT on the
// bridge radio — Wi-Fi provisioning service 0xFFE0 (same UUIDs as embed
// BleBridgeService) plus a small notify echo on 0xFFF0.

#include <cstdint>
#include <cstring>

#include "lwip/dhcp.h"
#include "lwip/init.h"
#include "lwip/netif.h"
#include "lwip/timeouts.h"
#include "netif/ethernet.h"

#include "kernel/rtos.h"
#include "log.h"
#include "net/lwip_netifs.h"
#include "net/net_link.h"

namespace {

net::NetLink  g_link;
struct netif  g_wl;
net::WifiLink g_wifi_state;

// --- BLE Wi-Fi provisioning sample (FFE0 / FFF0) ---------------------------

constexpr uint16_t kUuidProvSvc = 0xFFE0;
constexpr uint16_t kUuidSsid    = 0xFFE1;
constexpr uint16_t kUuidPass    = 0xFFE2;
constexpr uint16_t kUuidApply   = 0xFFE3;
constexpr uint16_t kUuidConsSvc = 0xFFF0;
constexpr uint16_t kUuidRx      = 0xFFF1;
constexpr uint16_t kUuidTx      = 0xFFF2;

struct BleRuntime {
    uint16_t h_ssid  = 0;
    uint16_t h_pass  = 0;
    uint16_t h_apply = 0;
    uint16_t h_rx    = 0;
    uint16_t h_tx    = 0;
    char     ssid[33]{};
    char     pass[65]{};
    bool     apply_pending = false;
    bool     started       = false;
};

BleRuntime g_ble;

void put_uuid16(uint8_t out[2], uint16_t uuid) noexcept
{
    out[0] = static_cast<uint8_t>(uuid & 0xFF);
    out[1] = static_cast<uint8_t>((uuid >> 8) & 0xFF);
}

bool ble_ok(const char* step, netlink::Status st) noexcept
{
    if (st == netlink::Status::Ok) return true;
    LOG_WARN("ble", "%s status=%d", step, static_cast<int>(st));
    return false;
}

bool build_ble_gatt() noexcept
{
    uint8_t u16[2];

    put_uuid16(u16, kUuidProvSvc);
    if (!ble_ok("add_svc FFE0", g_link.ble_gatt_add_service(u16, 2))) return false;

    put_uuid16(u16, kUuidSsid);
    if (!ble_ok("add_char FFE1",
                g_link.ble_gatt_add_char(u16, 2, netlink::kBlePropRead | netlink::kBlePropWrite,
                                         32, g_ble.h_ssid))) {
        return false;
    }
    put_uuid16(u16, kUuidPass);
    if (!ble_ok("add_char FFE2",
                g_link.ble_gatt_add_char(u16, 2, netlink::kBlePropWrite, 64, g_ble.h_pass))) {
        return false;
    }
    put_uuid16(u16, kUuidApply);
    if (!ble_ok("add_char FFE3",
                g_link.ble_gatt_add_char(u16, 2, netlink::kBlePropWrite, 1, g_ble.h_apply))) {
        return false;
    }

    put_uuid16(u16, kUuidConsSvc);
    if (!ble_ok("add_svc FFF0", g_link.ble_gatt_add_service(u16, 2))) return false;

    put_uuid16(u16, kUuidRx);
    if (!ble_ok("add_char FFF1",
                g_link.ble_gatt_add_char(u16, 2,
                                         netlink::kBlePropWrite | netlink::kBlePropWriteNr, 244,
                                         g_ble.h_rx))) {
        return false;
    }
    put_uuid16(u16, kUuidTx);
    if (!ble_ok("add_char FFF2",
                g_link.ble_gatt_add_char(u16, 2, netlink::kBlePropNotify, 244, g_ble.h_tx))) {
        return false;
    }
    return true;
}

bool start_ble_if_ready() noexcept
{
    if (g_ble.started) return true;
    if (!g_link.ready() || !g_link.peer_has_ble()) return false;

    if (!ble_ok("enable", g_link.ble_enable())) return false;
    const netlink::Status clear_st = g_link.ble_gatt_clear();
    if (clear_st != netlink::Status::Ok && clear_st != netlink::Status::BadState) {
        LOG_WARN("ble", "gatt_clear status=%d", static_cast<int>(clear_st));
        (void)g_link.ble_disable();
        return false;
    }
    if (!build_ble_gatt()) {
        (void)g_link.ble_disable();
        return false;
    }

    // Prefer a stable name; fall back to last-two STA MAC octets when known.
    char name[16] = "stm32-ble";
    const net::NetLink::WifiUp& up = g_link.wifi_up();
    if (up.sta_mac[0] | up.sta_mac[1] | up.sta_mac[2] | up.sta_mac[3] | up.sta_mac[4] |
        up.sta_mac[5]) {
        // snprintf may be heavy on bare metal; keep it simple.
        static const char hex[] = "0123456789ABCDEF";
        name[0] = 's';
        name[1] = 't';
        name[2] = 'm';
        name[3] = '-';
        name[4] = hex[(up.sta_mac[4] >> 4) & 0xF];
        name[5] = hex[up.sta_mac[4] & 0xF];
        name[6] = hex[(up.sta_mac[5] >> 4) & 0xF];
        name[7] = hex[up.sta_mac[5] & 0xF];
        name[8] = '\0';
    }

    if (!ble_ok("adv_start", g_link.ble_adv_start(name, 0))) {
        (void)g_link.ble_disable();
        return false;
    }

    g_ble.started = true;
    LOG_INFO("ble", "advertising as %s", name);
    return true;
}

void on_ble(const net::NetLink::BleEvt& ev, void*) noexcept
{
    using Kind = net::NetLink::BleEvtKind;
    switch (ev.kind) {
    case Kind::Connected:
        LOG_INFO("ble", "connected type=%u %02X:%02X:%02X:%02X:%02X:%02X",
                 static_cast<unsigned>(ev.addr_type), ev.addr[5], ev.addr[4], ev.addr[3],
                 ev.addr[2], ev.addr[1], ev.addr[0]);
        break;
    case Kind::Disconnected:
        LOG_INFO("ble", "disconnected reason=%u", static_cast<unsigned>(ev.reason));
        break;
    case Kind::Write:
        if (ev.handle == g_ble.h_ssid && ev.data && ev.data_len > 0) {
            const uint16_t n =
                ev.data_len < sizeof g_ble.ssid - 1 ? ev.data_len
                                                    : static_cast<uint16_t>(sizeof g_ble.ssid - 1);
            std::memcpy(g_ble.ssid, ev.data, n);
            g_ble.ssid[n] = '\0';
            LOG_INFO("ble", "ssid set (%u bytes)", static_cast<unsigned>(n));
        } else if (ev.handle == g_ble.h_pass && ev.data) {
            const uint16_t n =
                ev.data_len < sizeof g_ble.pass - 1 ? ev.data_len
                                                    : static_cast<uint16_t>(sizeof g_ble.pass - 1);
            std::memcpy(g_ble.pass, ev.data, n);
            g_ble.pass[n] = '\0';
            LOG_INFO("ble", "pass set (%u bytes)", static_cast<unsigned>(n));
        } else if (ev.handle == g_ble.h_apply && ev.data_len > 0 && ev.data[0] != 0) {
            // Defer wifi_config — nested Ctrl request from inside poll is unsafe.
            g_ble.apply_pending = true;
        } else if (ev.handle == g_ble.h_rx && ev.data && ev.data_len > 0 && g_ble.h_tx != 0) {
            (void)g_link.ble_notify(g_ble.h_tx, ev.data, ev.data_len);
        }
        break;
    case Kind::Cccd:
        LOG_INFO("ble", "cccd handle=%u bits=0x%04x", static_cast<unsigned>(ev.handle),
                 static_cast<unsigned>(ev.cccd));
        break;
    }
}

void pump_apply_wifi() noexcept
{
    if (!g_ble.apply_pending) return;
    g_ble.apply_pending = false;
    if (g_ble.ssid[0] == '\0') {
        LOG_WARN("ble", "apply: empty ssid");
        return;
    }
    const netlink::Status st = g_link.wifi_config(g_ble.ssid, g_ble.pass, true);
    LOG_INFO("ble", "wifi_config status=%d ssid=%s", static_cast<int>(st), g_ble.ssid);
}

// --- Wi-Fi / lwIP ----------------------------------------------------------

void pump_lwip(void*) noexcept
{
    sys_check_timeouts();
}

void on_frame(const uint8_t* frame, uint32_t len, void*) noexcept
{
    (void)net::wifi_netif_input(&g_wl, frame, len);
}

void on_wifi(bool up, void*) noexcept
{
    if (up) {
        LOG_INFO("net", "bridge associated, starting DHCP");
        dhcp_start(&g_wl);
    } else {
        LOG_WARN("net", "bridge lost the association");
        dhcp_release_and_stop(&g_wl);
        netif_set_down(&g_wl);
    }
}

} // namespace

int main()
{
    // The board layer has already brought up the clocks, pins, the USART3 or
    // SPI2 transport and the 1 kHz tick used by kernel::rtos::ticks_ms().
    lwip_init();

    ip4_addr_t zero{};
    g_wifi_state.link = &g_link;
    netif_add(&g_wl, &zero, &zero, &zero, &g_wifi_state, net::wifi_netif_init,
              ethernet_input);
    netif_set_default(&g_wl);

    g_link.init(&on_frame, nullptr, &pump_lwip, nullptr);
    g_link.set_wifi_cb(&on_wifi, nullptr);
    g_link.set_ble_cb(&on_ble, nullptr);

    for (;;) {
        g_link.poll();
        g_link.tick(kernel::rtos::ticks_ms());

        // After HELLO_ACK: enable host-driven BLE once if the peer has a radio.
        (void)start_ble_if_ready();
        pump_apply_wifi();

        // The application runs its sockets here; in an RTOS build another
        // task may own them and this loop runs in the network task.

        kernel::rtos::sleep_ms(1);
    }
}
