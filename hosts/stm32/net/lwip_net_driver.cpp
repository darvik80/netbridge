#include "net/lwip_net_driver.h"

#include <cstring>

#include "lwip/dhcp.h"
#include "lwip/dns.h"
#include "lwip/etharp.h"
#include "lwip/init.h"
#include "lwip/pbuf.h"
#include "lwip/sys.h"
#include "lwip/timeouts.h"
#include "log.h"
#include "net/dns_resolve_policy.h"
#include "net/net_if_select.h"
#include "netif/ethernet.h"
#include "chip.h"

namespace net {

namespace {

LwipNetDriver* g_driver = nullptr;

// tcp_output() calls linkoutput, and send_data() polls SPI while it waits for
// credit. A poll that delivered a TCP ACK would re-enter tcp_input() from
// inside tcp_output(). lwIP is not re-entrant: the outer output then stops
// with segments left on unsent and snd_buf at 0. Hold data frames until the
// link transmit returns, and feed them afterwards.
constexpr uint8_t  kDeferCap   = 24;
constexpr uint16_t kDeferFrame = 1520;
uint8_t  g_defer_buf[kDeferCap][kDeferFrame];
uint16_t g_defer_len[kDeferCap];
uint8_t  g_defer_head  = 0;
uint8_t  g_defer_count = 0;
uint8_t  g_tx_depth    = 0;

constexpr uint32_t kConnectTimeoutMs = 10000u;
constexpr uint32_t kSendTimeoutMs    = 20000u;
constexpr uint32_t kStatsPeriodMs    = 5000u;
constexpr uint32_t kWifiRetryMs      = 5000u;
// After a baud switch the link must stay clean this long before the tier counts
// as reliable; any CRC/oversize or link loss in the window drops one tier.
constexpr uint32_t kBaudSettleMs     = 15000u;

uint32_t ticks() noexcept { return kernel::rtos::ticks_ms(); }

bool dns_server_configured() noexcept
{
    // lwIP itself refuses to resolve when server 0 is unset, so mirror that.
    return !ip_addr_isany(dns_getserver(0));
}

void log_dns_fail(const char* host, DnsFail fail, uint32_t elapsed_ms) noexcept
{
    switch (fail) {
    case DnsFail::NoServer:
        LOG_WARN("net", "DNS: %s not resolved: no DNS server (DHCP option 6 missing)", host);
        break;
    case DnsFail::LinkDown:
        LOG_WARN("net", "DNS: %s not resolved: wl0 link down", host);
        break;
    case DnsFail::LinkLost:
        LOG_WARN("net", "DNS: %s not resolved: link dropped during the lookup", host);
        break;
    case DnsFail::Timeout:
        LOG_WARN("net", "DNS: %s not resolved: no answer in %lu ms", host,
                 static_cast<unsigned long>(elapsed_ms));
        break;
    case DnsFail::None:
        break;
    }
}

uint8_t id_of(void* arg) noexcept
{
    return static_cast<uint8_t>(reinterpret_cast<uintptr_t>(arg) & 0xFFu);
}

} // namespace

LwipNetDriver::LwipNetDriver(kernel::rtos::Event& net_wake,
                             kernel::rtos::Event& app_wake) noexcept
    : net_wake_(net_wake), app_wake_(app_wake)
{
    g_driver = this;
}

LwipNetDriver& lwip_driver() noexcept
{
    return *g_driver;
}

void LwipNetDriver::s_pump(void* ctx) noexcept
{
    auto* d = static_cast<LwipNetDriver*>(ctx);
    // send_data() calls this while tcp_output() is on the stack. A timer
    // here can retransmit and call tcp_output() again, which leaves snd_nxt
    // ahead of a hole on the unsent queue.
    if (g_tx_depth == 0) sys_check_timeouts();
    (void)d;
}

void LwipNetDriver::s_data_in(const uint8_t* frame, uint32_t len, void* ctx) noexcept
{
    auto* d = static_cast<LwipNetDriver*>(ctx);
    if (!d || !frame || len == 0) return;
    if (g_tx_depth != 0) {
        if (len > kDeferFrame || g_defer_count >= kDeferCap) {
            LOG_WARN("net", "deferred RX full, drop len %u", static_cast<unsigned>(len));
            return;
        }
        const uint8_t slot = static_cast<uint8_t>((g_defer_head + g_defer_count) % kDeferCap);
        std::memcpy(g_defer_buf[slot], frame, len);
        g_defer_len[slot] = static_cast<uint16_t>(len);
        ++g_defer_count;
        return;
    }
    if (wifi_netif_input(&d->wl0_, frame, len) == ERR_MEM) {
        LOG_WARN("net", "lwIP pbuf pool exhausted on RX");
    }
}

void LwipNetDriver::begin_link_tx() noexcept
{
    if (g_tx_depth != 0xFFu) ++g_tx_depth;
}

void LwipNetDriver::end_link_tx() noexcept
{
    if (g_tx_depth != 0) --g_tx_depth;
}

void LwipNetDriver::flush_deferred_rx() noexcept
{
    while (g_tx_depth == 0 && g_defer_count != 0) {
        const uint8_t slot = g_defer_head;
        const uint16_t len = g_defer_len[slot];
        g_defer_head = static_cast<uint8_t>((g_defer_head + 1u) % kDeferCap);
        --g_defer_count;
        if (wifi_netif_input(&wl0_, g_defer_buf[slot], len) == ERR_MEM) {
            LOG_WARN("net", "lwIP pbuf pool exhausted on deferred RX");
        }
    }
}

void LwipNetDriver::s_wifi_cb(bool up, void* ctx) noexcept
{
    static_cast<LwipNetDriver*>(ctx)->on_wifi(up);
}

void LwipNetDriver::on_wifi(bool up) noexcept
{
    associated_ = up;
    if (up) {
        // The C3 transmits with its station address and the AP drops frames
        // sourced elsewhere, so the bridged netif must reuse that address (the
        // UID-derived one in wifi_netif_init only covers the C3-less case).
        const uint8_t* mac = netlink_.wifi_up().sta_mac;
        const uint8_t or_all = static_cast<uint8_t>(mac[0] | mac[1] | mac[2] |
                                                    mac[3] | mac[4] | mac[5]);
        if (or_all != 0 && (mac[0] & 0x01u) == 0) {
            std::memcpy(wl0_.hwaddr, mac, 6);
        }
    } else {
        netlink_.poll();
        flush_deferred_rx();
    }
}

void LwipNetDriver::sync_wifi_link() noexcept
{
    if (associated_ == netif_is_link_up(&wl0_))
        return;
    if (associated_) {
        // A send can sit in tcp_output while the SPI peer recovers. The main
        // loop is blocked in that send, so the netif has to come back here or
        // every retry fails with ERR_RTE until the send timeout closes HTTP.
        netif_set_link_up(&wl0_);
        LOG_INFO("net", "wl0 link up");
    } else {
        netif_set_link_down(&wl0_);
        LOG_WARN("net", "wl0 link down");
    }
}

void LwipNetDriver::pump_all() noexcept
{
    netlink_.poll();
    flush_deferred_rx();
    // Long operations (DNS, connect, stalled sends) run here instead of the
    // main loop pass, so the heartbeats must carry on or the peer drops us.
    netlink_.tick(ticks());
    sync_wifi_link();
    sys_check_timeouts();
}

//------------------------------------------------------------------------------
// Event ring
//------------------------------------------------------------------------------

bool LwipNetDriver::ring_space(uint16_t events) const noexcept
{
    kernel::rtos::CritSection cs;
    return static_cast<uint16_t>(kEventCap - ev_count_) >= events;
}

void LwipNetDriver::push_event(EvKind kind, uint8_t conn,
                               const uint8_t* data, uint16_t len) noexcept
{
    bool pushed = false;
    {
        kernel::rtos::CritSection cs;
        if (ev_count_ < kEventCap) {
            RxEvent& e = events_[ev_tail_];
            e.kind = kind;
            e.conn = conn;
            e.len  = (len <= kChunkCap) ? len : kChunkCap;
            if (e.len > 0 && data) std::memcpy(e.data, data, e.len);
            ev_tail_ = static_cast<uint8_t>((ev_tail_ + 1u) % kEventCap);
            ++ev_count_;
            pushed = true;
        }
    }
    if (pushed) app_wake_.signal();
}

bool LwipNetDriver::pop_event(RxEvent& out) noexcept
{
    kernel::rtos::CritSection cs;
    if (ev_count_ == 0) return false;
    out = events_[ev_head_];
    ev_head_ = static_cast<uint8_t>((ev_head_ + 1u) % kEventCap);
    --ev_count_;
    return true;
}

void LwipNetDriver::drain_events(kernel::NetMux& mux) noexcept
{
    RxEvent ev{};
    while (pop_event(ev)) {
        switch (ev.kind) {
        case EvKind::Accept:
            mux.on_driver_accept(ev.conn);
            break;
        case EvKind::Recv:
            if (udp_mask_ & (1u << ev.conn)) {
                if (udp_conn_ != static_cast<int8_t>(ev.conn)) {
                    udp_conn_ = static_cast<int8_t>(ev.conn);
                    udp_len_  = 0;
                }
                const uint16_t space = static_cast<uint16_t>(kMaxUdpDgram - udp_len_);
                const uint16_t take  = ev.len < space ? ev.len : space;
                if (take > 0) {
                    std::memcpy(udp_buf_ + udp_len_, ev.data, take);
                    udp_len_ = static_cast<uint16_t>(udp_len_ + take);
                }
            } else {
                mux.on_driver_recv(ev.conn, ev.data, ev.len);
            }
            break;
        case EvKind::FrameEnd:
            if ((udp_mask_ & (1u << ev.conn)) &&
                udp_conn_ == static_cast<int8_t>(ev.conn) && udp_len_ > 0) {
                const uint16_t n = udp_len_;
                udp_len_  = 0;
                udp_conn_ = -1;
                mux.on_driver_recv(ev.conn, udp_buf_, n);
            }
            break;
        case EvKind::Close:
            if (udp_conn_ == static_cast<int8_t>(ev.conn)) {
                udp_len_  = 0;
                udp_conn_ = -1;
            }
            mux.on_driver_close(ev.conn, 0);
            break;
        }
    }
}

void LwipNetDriver::pump_peer_logs() noexcept
{
    char text[NetLink::kPeerLogTextMax + 1];
    uint8_t level = 0;
    uint32_t len  = 0;
    while (netlink_.pop_peer_log(level, text, NetLink::kPeerLogTextMax, len)) {
        text[len] = '\0';
        if (level <= 1)      LOG_DEBUG("c3", "%s", text);
        else if (level == 2) LOG_INFO("c3", "%s", text);
        else if (level == 3) LOG_WARN("c3", "%s", text);
        else                 LOG_CRIT("c3", "%s", text);
    }
}

//------------------------------------------------------------------------------
// lwIP sockets
//------------------------------------------------------------------------------

int LwipNetDriver::alloc_inbound_id() noexcept
{
    for (uint8_t i = 0; i < kMaxSockets; ++i) {
        if ((in_use_mask_ & (1u << i)) == 0) return static_cast<int>(i);
    }
    return -1;
}

void LwipNetDriver::free_slot(uint8_t id) noexcept
{
    if (id >= kMaxSockets) return;
    slots_[id] = Slot{};
    in_use_mask_ = static_cast<uint16_t>(in_use_mask_ & ~(1u << id));
    udp_mask_ = static_cast<uint8_t>(udp_mask_ & ~(1u << id));
}

bool LwipNetDriver::resolve(const char* host, ip_addr_t& out) noexcept
{
    ip4_addr_t literal;
    if (ip4addr_aton(host, &literal)) {
        ip_addr_copy_from_ip4(out, literal);
        return true;
    }

    const DnsFail start_fail =
        dns_start_fail(netif_is_link_up(&wl0_), dns_server_configured());
    if (start_fail != DnsFail::None) {
        log_dns_fail(host, start_fail, 0);
        return false;
    }

    dns_ctx_.done = false;
    dns_ctx_.result = -1;
    const err_t started = dns_gethostbyname(host, &dns_ctx_.addr, &LwipNetDriver::s_dns_done, &dns_ctx_);
    if (started == ERR_OK) {
        // A cached answer is copied to dns_ctx_.addr and no callback is invoked.
        out = dns_ctx_.addr;
        return true;
    }
    if (started != ERR_INPROGRESS) {
        LOG_WARN("net", "DNS: %s failed to start (%d)", host, static_cast<int>(started));
        return false;
    }

    const uint32_t start = ticks();
    bool link_lost = false;
    while (!dns_ctx_.done) {
        pump_all();
        if (!netif_is_link_up(&wl0_)) link_lost = true;
        if (ticks() - start >= kDnsResolveDeadlineMs) {
            log_dns_fail(host, dns_deadline_fail(link_lost), kDnsResolveDeadlineMs);
            return false;
        }
        kernel::rtos::sleep_ms(5);
    }
    if (dns_ctx_.result != ERR_OK) {
        return false; // s_dns_done already logged the resolver's verdict.
    }
    out = dns_ctx_.addr;
    return true;
}

void LwipNetDriver::s_dns_done(const char* name, const ip_addr_t* ip, void* arg) noexcept
{
    auto* ctx = static_cast<DnsCtx*>(arg);
    if (ip) {
        ctx->addr = *ip;
        ctx->result = ERR_OK;
    } else {
        ctx->result = ERR_VAL;
        LOG_WARN("net", "DNS: %s not found", name ? name : "?");
    }
    ctx->done = true;
}

err_t LwipNetDriver::s_connected(void* arg, tcp_pcb* pcb, err_t err) noexcept
{
    auto* ctx = static_cast<ConnectCtx*>(arg);
    (void)pcb;
    ctx->ok = (err == ERR_OK);
    ctx->done = true;
    return ERR_OK;
}

bool LwipNetDriver::tcp_open(uint8_t id, const char* host, uint16_t port) noexcept
{
    ip_addr_t addr;
    if (!resolve(host, addr)) return false;

    tcp_pcb* pcb = tcp_new_ip_type(IPADDR_TYPE_V4);
    if (!pcb) {
        LOG_WARN("net", "TCP: no PCB");
        return false;
    }

    connect_ctx_.done = false;
    connect_ctx_.ok = false;
    connecting_pcb_ = pcb;
    connecting_ = true;

    tcp_arg(pcb, &connect_ctx_);
    tcp_err(pcb, &LwipNetDriver::s_tcp_err);
    tcp_recv(pcb, &LwipNetDriver::s_tcp_recv);

    const err_t e = tcp_connect(pcb, &addr, port, &LwipNetDriver::s_connected);
    if (e != ERR_OK) {
        connecting_ = false;
        connecting_pcb_ = nullptr;
        LOG_WARN("net", "TCP connect setup failed (%d)", static_cast<int>(e));
        return false;
    }

    const uint32_t start = ticks();
    while (!connect_ctx_.done) {
        pump_all();
        if (ticks() - start >= kConnectTimeoutMs) break;
        kernel::rtos::sleep_ms(5);
    }

    const bool ok = connect_ctx_.done && connect_ctx_.ok;
    connecting_ = false;
    if (!ok) {
        if (connecting_pcb_ == pcb) {
            tcp_arg(pcb, nullptr);
            tcp_recv(pcb, nullptr);
            tcp_err(pcb, nullptr);
            tcp_abort(pcb);
            connecting_pcb_ = nullptr;
        }
        LOG_WARN("net", "TCP: %s:%u did not connect", host, static_cast<unsigned>(port));
        return false;
    }

    tcp_arg(pcb, reinterpret_cast<void*>(static_cast<uintptr_t>(id)));
    tcp_err(pcb, &LwipNetDriver::s_tcp_err);

    slots_[id].tcp = pcb;
    slots_[id].used = true;
    in_use_mask_ = static_cast<uint16_t>(in_use_mask_ | (1u << id));
    udp_mask_ = static_cast<uint8_t>(udp_mask_ & ~(1u << id));
    return true;
}

bool LwipNetDriver::udp_open(uint8_t id, const char* host, uint16_t port) noexcept
{
    ip_addr_t addr;
    if (!resolve(host, addr)) return false;

    udp_pcb* pcb = udp_new_ip_type(IPADDR_TYPE_V4);
    if (!pcb) {
        LOG_WARN("net", "UDP: no PCB");
        return false;
    }
    udp_recv(pcb, [](void* arg, udp_pcb*, pbuf* p, const ip_addr_t*, u16_t) {
        auto* d = g_driver;
        const uint8_t slot = id_of(arg);
        if (!d || !p) return;
        uint16_t chunks = 0;
        for (pbuf* q = p; q; q = q->next) {
            chunks = static_cast<uint16_t>(chunks + (q->len + kChunkCap - 1) / kChunkCap);
        }
        if (!d->ring_space(static_cast<uint16_t>(chunks + 1))) {
            LOG_WARN("net", "UDP: event ring full, datagram dropped");
            pbuf_free(p);
            return;
        }
        for (pbuf* q = p; q; q = q->next) {
            const uint8_t* base = static_cast<const uint8_t*>(q->payload);
            uint16_t remaining = q->len;
            uint16_t off = 0;
            while (remaining > 0) {
                const uint16_t take = remaining > kChunkCap ? kChunkCap : remaining;
                d->push_event(EvKind::Recv, slot, base + off, take);
                off = static_cast<uint16_t>(off + take);
                remaining = static_cast<uint16_t>(remaining - take);
            }
        }
        d->push_event(EvKind::FrameEnd, slot, nullptr, 0);
        pbuf_free(p);
    }, reinterpret_cast<void*>(static_cast<uintptr_t>(id)));

    const err_t e = udp_connect(pcb, &addr, port);
    if (e != ERR_OK) {
        udp_remove(pcb);
        LOG_WARN("net", "UDP connect failed (%d)", static_cast<int>(e));
        return false;
    }

    slots_[id].udp = pcb;
    slots_[id].used = true;
    in_use_mask_ = static_cast<uint16_t>(in_use_mask_ | (1u << id));
    udp_mask_ = static_cast<uint8_t>(udp_mask_ | (1u << id));
    return true;
}

err_t LwipNetDriver::s_accept(void* arg, tcp_pcb* newpcb, err_t err) noexcept
{
    (void)arg;
    auto* d = g_driver;
    if (!d || err != ERR_OK || !newpcb) return ERR_VAL;

    const int id = d->alloc_inbound_id();
    if (id < 0) {
        LOG_WARN("net", "listener: no free socket slot");
        return ERR_MEM;
    }
    const uint8_t sid = static_cast<uint8_t>(id);
    tcp_arg(newpcb, reinterpret_cast<void*>(static_cast<uintptr_t>(sid)));
    tcp_recv(newpcb, &LwipNetDriver::s_tcp_recv);
    tcp_err(newpcb, &LwipNetDriver::s_tcp_err);

    d->slots_[sid].tcp = newpcb;
    d->slots_[sid].used = true;
    d->in_use_mask_ = static_cast<uint16_t>(d->in_use_mask_ | (1u << sid));
    d->push_event(EvKind::Accept, sid, nullptr, 0);
    return ERR_OK;
}

err_t LwipNetDriver::s_tcp_recv(void* arg, tcp_pcb* pcb, pbuf* p, err_t err) noexcept
{
    auto* d = g_driver;
    if (!d) return ERR_VAL;
    const uint8_t id = id_of(arg);

    if (!p) {
        d->push_event(EvKind::Close, id, nullptr, 0);
        d->free_slot(id);
        tcp_arg(pcb, nullptr);
        tcp_recv(pcb, nullptr);
        tcp_err(pcb, nullptr);
        // A failed close leaves the unacked segment allocated. Those copies
        // stay in the lwIP heap after the PCB is gone, and the next stream
        // write then fails with ERR_MEM.
        if (pcb->unacked != nullptr || pcb->unsent != nullptr) {
            tcp_abort(pcb);
        } else if (tcp_close(pcb) != ERR_OK) {
            tcp_abort(pcb);
        }
        return ERR_OK;
    }
    if (err != ERR_OK) {
        pbuf_free(p);
        return ERR_OK;
    }

    const uint16_t chunks = static_cast<uint16_t>((p->tot_len + kChunkCap - 1) / kChunkCap);
    if (!d->ring_space(chunks)) {
        return ERR_MEM;   // lwIP keeps the pbuf and retries; no data is lost
    }

    for (pbuf* q = p; q; q = q->next) {
        const uint8_t* base = static_cast<const uint8_t*>(q->payload);
        uint16_t remaining = q->len;
        uint16_t off = 0;
        while (remaining > 0) {
            const uint16_t take = remaining > kChunkCap ? kChunkCap : remaining;
            d->push_event(EvKind::Recv, id, base + off, take);
            off = static_cast<uint16_t>(off + take);
            remaining = static_cast<uint16_t>(remaining - take);
        }
    }

    const u16_t total = p->tot_len;
    pbuf_free(p);
    tcp_recved(pcb, total);
    return ERR_OK;
}

void LwipNetDriver::s_tcp_err(void* arg, err_t err) noexcept
{
    auto* d = g_driver;
    if (!d) return;
    if (arg == &d->connect_ctx_) {
        d->connect_ctx_.ok = false;
        d->connect_ctx_.done = true;
        d->connecting_pcb_ = nullptr;
        return;
    }
    d->tcp_error(id_of(arg), static_cast<int>(err));
}

void LwipNetDriver::tcp_error(uint8_t id, int err) noexcept
{
    if (id >= kMaxSockets || !slots_[id].used) return;
    LOG_WARN("net", "socket %u aborted (%d)", static_cast<unsigned>(id), err);
    free_slot(id);
    push_event(EvKind::Close, id, nullptr, 0);
}

bool LwipNetDriver::tcp_send_all(uint8_t id, const uint8_t* data, uint32_t len) noexcept
{
    tcp_pcb* pcb = slots_[id].tcp;
    if (!pcb) return false;

    // tcp_write copies into the 32 KiB lwIP heap. tcp_sndbuf keeps the copies
    // inside TCP_SND_BUF, about 8 MSS. Queue the next MSS as soon as that
    // window has room. Waiting for each ACK leaves one segment in flight and
    // the peer then delays the ACK.
    uint32_t off = 0;
    uint32_t last_progress = ticks();
    u32_t last_ack = pcb->lastack;

    auto alive = [&]() noexcept -> bool {
        return id < kMaxSockets && slots_[id].used && slots_[id].tcp == pcb;
    };
    auto note_ack = [&]() noexcept {
        if (!alive()) return;
        if (pcb->lastack != last_ack) {
            last_ack = pcb->lastack;
            last_progress = ticks();
        }
    };
    auto stalled = [&]() noexcept -> bool {
        return ticks() - last_progress >= kSendTimeoutMs;
    };
    auto pump_wait = [&]() noexcept {
        pump_all();
        note_ack();
        IWDG->KR = 0xAAAAu;
        kernel::rtos::sleep_ms(2);
    };

    while (off < len) {
        if (!alive()) return false;

        const uint32_t space = tcp_sndbuf(pcb);
        if (space == 0) {
            (void)tcp_output(pcb);
            pump_wait();
            if (!alive()) return false;
            if (stalled()) {
                LOG_WARN("net", "TCP send timeout on socket %u", static_cast<unsigned>(id));
                return false;
            }
            continue;
        }

        uint32_t chunk = len - off;
        if (chunk > space) chunk = space;
        if (chunk > TCP_MSS) chunk = TCP_MSS;

        const err_t e = tcp_write(pcb, data + off, static_cast<u16_t>(chunk), TCP_WRITE_FLAG_COPY);
        if (e == ERR_MEM) {
            (void)tcp_output(pcb);
            pump_wait();
            if (!alive()) return false;
            if (stalled()) {
                LOG_WARN("net", "TCP send timeout on socket %u (sndbuf %u credit %u)",
                         static_cast<unsigned>(id), static_cast<unsigned>(tcp_sndbuf(pcb)),
                         static_cast<unsigned>(netlink_.tx_credit()));
                return false;
            }
            continue;
        }
        if (e != ERR_OK) {
            LOG_WARN("net", "tcp_write failed (%d) on socket %u", static_cast<int>(e),
                     static_cast<unsigned>(id));
            return false;
        }

        const err_t oe = tcp_output(pcb);
        if (oe != ERR_OK && oe != ERR_MEM && oe != ERR_IF && oe != ERR_BUF && oe != ERR_RTE) {
            LOG_WARN("net", "tcp_output %d on socket %u", static_cast<int>(oe),
                     static_cast<unsigned>(id));
            return false;
        }
        // ACKs that arrived during tcp_output stay deferred until this returns.
        // Feeding them now frees sndbuf before the defer queue fills and drops.
        flush_deferred_rx();
        off += chunk;
        last_progress = ticks();
    }

    (void)tcp_output(pcb);
    flush_deferred_rx();
    return true;
}

bool LwipNetDriver::tcp_drain(uint8_t id, tcp_pcb* pcb) noexcept
{
    if (!pcb) return false;

    uint32_t last_progress = ticks();
    u32_t last_ack = pcb->lastack;

    for (;;) {
        if (id >= kMaxSockets || !slots_[id].used || slots_[id].tcp != pcb) return false;
        if (pcb->unsent == nullptr && pcb->unacked == nullptr) return true;

        (void)tcp_output(pcb);
        pump_all();
        if (id >= kMaxSockets || !slots_[id].used || slots_[id].tcp != pcb) return false;
        if (pcb->lastack != last_ack) {
            last_ack = pcb->lastack;
            last_progress = ticks();
        }
        IWDG->KR = 0xAAAAu;
        if (ticks() - last_progress >= kSendTimeoutMs) {
            LOG_WARN("net", "TCP drain timeout on socket %u (sndbuf %u credit %u)",
                     static_cast<unsigned>(id), static_cast<unsigned>(tcp_sndbuf(pcb)),
                     static_cast<unsigned>(netlink_.tx_credit()));
            return false;
        }
        kernel::rtos::sleep_ms(2);
    }
}

//------------------------------------------------------------------------------
// NetDriver operations
//------------------------------------------------------------------------------

bool LwipNetDriver::run_cmd(Cmd& c) noexcept
{
    cmd_mutex_.lock();
    c.done = false;
    c.ok   = false;
    cmd_done_.clear();
    pending_cmd_ = &c;
    net_wake_.signal();

    while (!c.done) {
        // The caller is the app thread, blocked here instead of its loop, so a
        // long socket command would otherwise miss the 8 s IWDG window.
        IWDG->KR = 0xAAAAu;
        cmd_done_.wait(50);
    }
    IWDG->KR = 0xAAAAu;
    const bool ok = c.ok;
    cmd_mutex_.unlock();
    return ok;
}

void LwipNetDriver::process_cmd() noexcept
{
    Cmd* c = pending_cmd_;
    if (!c) return;
    pending_cmd_ = nullptr;

    switch (c->kind) {
    case CmdKind::Listen:
        c->ok = cmd_listen(c->port);
        break;
    case CmdKind::StopListen:
        cmd_stop_listen();
        c->ok = true;
        break;
    case CmdKind::Connect:
        c->ok = cmd_connect(*c);
        break;
    case CmdKind::Send:
        c->ok = cmd_send(*c);
        break;
    case CmdKind::Close:
        cmd_close(c->id);
        c->ok = true;
        break;
    case CmdKind::WifiConnect:
        c->ok = netlink_.wifi_connect() == netlink::Status::Ok;
        break;
    case CmdKind::WifiDisconnect:
        c->ok = netlink_.wifi_disconnect() == netlink::Status::Ok;
        break;
    case CmdKind::OtaBegin:
        c->ok = netlink_.ota_begin(c->tx_len, c->tx_data) == netlink::Status::Ok;
        break;
    case CmdKind::OtaWrite:
        c->ok = netlink_.ota_write(c->tx_data, static_cast<uint16_t>(c->tx_len));
        break;
    case CmdKind::OtaEnd:
        c->ok = netlink_.ota_end() == netlink::Status::Ok;
        break;
    case CmdKind::OtaAbort:
        (void)netlink_.ota_abort();
        c->ok = true;
        break;
    case CmdKind::None:
        c->ok = false;
        break;
    }

    c->done = true;
    cmd_done_.signal();
}

bool LwipNetDriver::cmd_listen(uint16_t port) noexcept
{
    if (listen_pcb_ || port == 0) return false;

    tcp_pcb* pcb = tcp_new_ip_type(IPADDR_TYPE_V4);
    if (!pcb) return false;

    err_t e = tcp_bind(pcb, IP_ADDR_ANY, port);
    if (e != ERR_OK) {
        tcp_close(pcb);
        return false;
    }
    pcb = tcp_listen_with_backlog(pcb, TCP_DEFAULT_LISTEN_BACKLOG);
    if (!pcb) return false;

    tcp_arg(pcb, this);
    tcp_accept(pcb, &LwipNetDriver::s_accept);
    listen_pcb_ = pcb;
    LOG_INFO("net", "TCP listener on port %u", static_cast<unsigned>(port));
    return true;
}

void LwipNetDriver::cmd_stop_listen() noexcept
{
    if (!listen_pcb_) return;
    tcp_arg(listen_pcb_, nullptr);
    tcp_accept(listen_pcb_, nullptr);
    tcp_close(listen_pcb_);
    listen_pcb_ = nullptr;
}

bool LwipNetDriver::cmd_connect(Cmd& c) noexcept
{
    if (c.id >= kMaxSockets || slots_[c.id].used) return false;
    if (c.proto == KERNEL_PROTO_UDP) return udp_open(c.id, c.host, c.port);
    return tcp_open(c.id, c.host, c.port);
}

bool LwipNetDriver::cmd_send(Cmd& c) noexcept
{
    if (c.id >= kMaxSockets || !slots_[c.id].used) return false;
    if (!c.tx_data || c.tx_len == 0) return true;

    if (slots_[c.id].udp) {
        pbuf* p = pbuf_alloc(PBUF_TRANSPORT, static_cast<u16_t>(c.tx_len), PBUF_RAM);
        if (!p) return false;
        if (pbuf_take(p, c.tx_data, static_cast<u16_t>(c.tx_len)) != ERR_OK) {
            pbuf_free(p);
            return false;
        }
        const err_t e = udp_send(slots_[c.id].udp, p);
        pbuf_free(p);
        return e == ERR_OK;
    }
    return tcp_send_all(c.id, c.tx_data, c.tx_len);
}

void LwipNetDriver::cmd_close(uint8_t id) noexcept
{
    if (id >= kMaxSockets || !slots_[id].used) return;
    Slot& s = slots_[id];
    if (s.tcp) {
        tcp_pcb* pcb = s.tcp;
        // HTTP closes right after the last queued byte. Drain first so the
        // close does not abort segments that are still waiting for an ACK.
        if (!tcp_drain(id, pcb)) {
            if (slots_[id].used && slots_[id].tcp == pcb) tcp_abort(pcb);
        } else {
            tcp_arg(pcb, nullptr);
            tcp_recv(pcb, nullptr);
            tcp_err(pcb, nullptr);
            if (tcp_close(pcb) != ERR_OK) {
                tcp_abort(pcb);
            }
        }
        s.tcp = nullptr;
    }
    if (s.udp) {
        udp_remove(s.udp);
    }
    free_slot(id);
}

bool LwipNetDriver::start_server(uint16_t port) noexcept
{
    Cmd c{};
    c.kind = CmdKind::Listen;
    c.port = port;
    return run_cmd(c);
}

void LwipNetDriver::stop_server() noexcept
{
    Cmd c{};
    c.kind = CmdKind::StopListen;
    run_cmd(c);
}

bool LwipNetDriver::open_client(uint8_t id, KernelSockProto proto,
                                const char* host, uint16_t port) noexcept
{
    if (!host || host[0] == '\0' || port == 0) return false;

    Cmd c{};
    c.kind  = CmdKind::Connect;
    c.id    = id;
    c.proto = proto;
    c.port  = port;
    std::strncpy(c.host, host, sizeof c.host - 1);
    c.host[sizeof c.host - 1] = '\0';
    return run_cmd(c);
}

int32_t LwipNetDriver::send(uint8_t id, const uint8_t* data, uint32_t len) noexcept
{
    Cmd c{};
    c.kind    = CmdKind::Send;
    c.id      = id;
    c.tx_data = data;
    c.tx_len  = len;
#if defined(STM32H743xx)
    volatile uint32_t* crumb = reinterpret_cast<volatile uint32_t*>(0x38800040u);
    crumb[3] = 13u;
    crumb[4] = len;
#endif
    const bool ok = run_cmd(c);
#if defined(STM32H743xx)
    crumb[3] = 14u;
#endif
    return ok ? static_cast<int32_t>(len) : -1;
}

void LwipNetDriver::close(uint8_t id) noexcept
{
    Cmd c{};
    c.kind = CmdKind::Close;
    c.id   = id;
    run_cmd(c);
}

bool LwipNetDriver::wifi_connect() noexcept
{
    Cmd c{};
    c.kind = CmdKind::WifiConnect;
    return run_cmd(c);
}

bool LwipNetDriver::wifi_disconnect() noexcept
{
    Cmd c{};
    c.kind = CmdKind::WifiDisconnect;
    return run_cmd(c);
}

bool LwipNetDriver::ctl_status(KernelNetCtlStatus& out) noexcept
{
    Status s;
    status(s);

    out = {};
    out.baud         = s.baud;
    out.peer_version = s.peer_version;
    out.uptime_s     = kernel::rtos::ticks_ms() / 1000u;
    out.rx_frames    = s.rx_frames;
    out.tx_frames    = s.tx_frames;
    out.crc_errors   = s.crc_errors;
    out.oversize     = s.oversize;
    out.rssi         = s.rssi;
    out.tx_credit    = s.peer_valid ? s.peer.tx_credit : 0u;
    out.ready              = s.netlink_ready ? 1u : 0u;
    out.associated         = s.associated ? 1u : 0u;
    out.has_ip             = s.has_ip ? 1u : 0u;
    out.needs_provisioning = s.needs_provisioning ? 1u : 0u;
    out.channel            = s.channel;
    std::memcpy(out.ip, s.ip, sizeof out.ip);
    std::memcpy(out.ssid, s.ssid, sizeof out.ssid);
    return true;
}

bool LwipNetDriver::ctl_peer_mem(KernelPeerMem& out) noexcept
{
    kernel::rtos::CritSection cs;
    out = {};
    if (!status_.peer_valid) return false;
    out.heap_free     = status_.peer.heap_free;
    out.heap_min_free = status_.peer.heap_min_free;
    out.uptime_s      = status_.peer.uptime_s;
    out.valid         = 1;
    return true;
}

bool LwipNetDriver::ctl_ota_begin(uint32_t size, const uint8_t sha256[32]) noexcept
{
    Cmd c{};
    c.kind    = CmdKind::OtaBegin;
    c.tx_len  = size;
    c.tx_data = sha256;
    return run_cmd(c);
}

bool LwipNetDriver::ctl_ota_write(const uint8_t* data, uint32_t len) noexcept
{
    if (!data || len == 0 || len > netlink::kMaxPayload) return false;
    Cmd c{};
    c.kind    = CmdKind::OtaWrite;
    c.tx_data = data;
    c.tx_len  = len;
    return run_cmd(c);
}

bool LwipNetDriver::ctl_ota_end() noexcept
{
    Cmd c{};
    c.kind = CmdKind::OtaEnd;
    return run_cmd(c);
}

void LwipNetDriver::ctl_ota_abort() noexcept
{
    Cmd c{};
    c.kind = CmdKind::OtaAbort;
    (void)run_cmd(c);
}

//------------------------------------------------------------------------------
// Status and the net thread
//------------------------------------------------------------------------------

bool LwipNetDriver::is_up() const noexcept
{
    kernel::rtos::CritSection cs;
    return status_.has_ip;
}

const char* LwipNetDriver::ip() const noexcept
{
    kernel::rtos::CritSection cs;
    return status_.ip;
}

void LwipNetDriver::status(Status& out) const noexcept
{
    kernel::rtos::CritSection cs;
    out = status_;
}

void LwipNetDriver::update_status() noexcept
{
    bool changed_up = false;
    bool now_up = false;
    char now_ip[16] = {};

    {
        kernel::rtos::CritSection cs;
        Status& s = status_;
        s.netlink_ready = netlink_.ready();
        s.baud          = netlink_.baud();
        s.associated    = associated_;
        s.rx_frames     = netlink_.rx_frames();
        s.tx_frames     = netlink_.tx_frames();
        s.crc_errors    = netlink_.crc_errors();
        s.oversize      = netlink_.oversize();
        s.peer_version  = netlink_.peer_version();
        s.needs_provisioning = netlink_.peer_needs_provisioning();

        const NetLink::WifiUp& w = netlink_.wifi_up();
        std::memcpy(s.ssid, w.ssid, sizeof s.ssid);
        std::memcpy(s.bssid, w.bssid, sizeof s.bssid);
        s.rssi = w.rssi;
        s.channel = w.channel;

        const bool has_ip = associated_ && netif_is_link_up(&wl0_) &&
                            dhcp_started_ && dhcp_supplied_address(&wl0_) &&
                            !ip4_addr_isany(netif_ip4_addr(&wl0_));
        s.has_ip = has_ip;
        if (has_ip) {
            ip4addr_ntoa_r(netif_ip4_addr(&wl0_), s.ip, sizeof s.ip);
        } else {
            s.ip[0] = '\0';
        }

        now_up = has_ip;
        if (now_up != published_up_) {
            published_up_ = now_up;
            changed_up = true;
            std::memcpy(now_ip, s.ip, sizeof now_ip);
        }
    }

    if (changed_up && link_cb_) {
        link_cb_(now_up, now_ip, link_ctx_);
    }
}

void LwipNetDriver::update_default_netif() noexcept
{
    const bool eth_addr = !ip4_addr_isany(netif_ip4_addr(&eth0_));
    const bool wifi_addr = !ip4_addr_isany(netif_ip4_addr(&wl0_));

    kernel::net::IfState eth{netif_is_link_up(&eth0_) != 0, eth_addr};
    kernel::net::IfState wifi{netif_is_link_up(&wl0_) != 0, wifi_addr};
    const kernel::net::IfIndex idx = kernel::net::select_default(eth, wifi);
    struct netif* want = (idx == kernel::net::IfIndex::Eth) ? &eth0_
                       : (idx == kernel::net::IfIndex::Wifi) ? &wl0_ : nullptr;
    if (want && netif_default != want) netif_set_default(want);
}

void LwipNetDriver::run()
{
    lwip_init();
    netlink_.init(&LwipNetDriver::s_data_in, this, &LwipNetDriver::s_pump, this);
    netlink_.set_wifi_cb(&LwipNetDriver::s_wifi_cb, this);

    ip4_addr_t any;
    IP4_ADDR(&any, 0, 0, 0, 0);

    netif_add(&eth0_, &any, &any, &any, nullptr, &eth_stub_init, &ethernet_input);
    netif_set_up(&eth0_);
    netif_set_link_down(&eth0_);

    wifi_link_.link = &netlink_;
    netif_add(&wl0_, &any, &any, &any, &wifi_link_, &wifi_netif_init, &ethernet_input);
    netif_set_up(&wl0_);
    netif_set_link_down(&wl0_);
    netif_set_default(&wl0_);

    LOG_INFO("net", "lwIP 2.2 raw API, eth0 stub + wl0 bridge");

    for (;;) {
        IWDG->KR = 0xAAAAu;
        netlink_.poll();
        flush_deferred_rx();

        // Timestamp after poll: a frame handled there advances last_rx, and a
        // stale now would make the silence subtraction wrap around.
        const uint32_t now = ticks();
        netlink_.tick(now);
        if (pending_cmd_) process_cmd();

        const bool link_was_up = netif_is_link_up(&wl0_);
        sync_wifi_link();
        if (!link_was_up && associated_) {
            // Each association carries a fresh C3 station address (applied
            // in on_wifi), so the DHCP client starts over with it.
            if (dhcp_started_) {
                dhcp_release_and_stop(&wl0_);
                dhcp_started_ = false;
            }
            dhcp_started_ = dhcp_start(&wl0_) == ERR_OK;
        }

        if (netlink_.ready() && (!link_was_ready_ || netlink_.take_peer_restart())) {
            // A fresh handshake means the peer just booted (or rebooted faster
            // than the silence timer): its RAM credential state is unknown, so
            // hand it ours again.
            boot_wifi_sent_ = false;
            wifi_retry_at_ms_ = now;
        }
        link_was_ready_ = netlink_.ready();

        // Push credentials only while the peer is not yet associated. A WIFI_CONFIG
        // while already up forces disconnect/reconnect on the C3, drops DHCP on wl0,
        // and blocks this thread up to 3 s waiting for the reply.
        if (netlink_.ready() && !boot_wifi_sent_ && wifi_ssid_ && wifi_ssid_[0] != '\0' &&
            static_cast<int32_t>(now - wifi_retry_at_ms_) >= 0) {
            if (associated_) {
                boot_wifi_sent_ = true;
            } else {
                boot_wifi_sent_ = true;
                const netlink::Status st = netlink_.wifi_config(wifi_ssid_, wifi_pass_, true);
                if (st == netlink::Status::Unsupported) {
                    // Retrying cannot succeed: the peer firmware does not implement
                    // the operation at all, unlike a transient rejection.
                    LOG_WARN("net", "peer does not accept Wi-Fi config, leaving Wi-Fi unprovisioned");
                } else if (st == netlink::Status::Timeout) {
                    // No reply within 3 s: UART/netlink RX died or C3 is wedged, not a bad SSID.
                    LOG_WARN("net", "Wi-Fi config timed out (no reply from C3)");
                    boot_wifi_sent_ = false;
                    wifi_retry_at_ms_ = now + kWifiRetryMs;
                } else if (st != netlink::Status::Ok) {
                    LOG_WARN("net", "C3 rejected Wi-Fi config (%u)", static_cast<unsigned>(st));
                    boot_wifi_sent_ = false;
                    wifi_retry_at_ms_ = now + kWifiRetryMs;
                }
            }
        }

        // EVT_UP can be lost across a half-open handshake; poll WIFI_STATUS as a
        // backstop so static/DHCP bring-up is not stuck on wifi=down forever.
        if (netlink_.ready() && !associated_ &&
            static_cast<int32_t>(now - wifi_status_at_ms_) >= 0) {
            wifi_status_at_ms_ = now + 2000u;
            netlink::WifiStatusReply st{};
            (void)netlink_.wifi_status(st);
        }

        if (netlink_.ready()) {
            if (ready_since_ms_ == 0) {
                ready_since_ms_ = now;
                last_stats_ms_ = now;
                fast_baud_tried_ = false;
            } else if (now - ready_since_ms_ >= 5000u && !fast_baud_tried_) {
                fast_baud_tried_ = true;
                if (netlink_.upgrade_baud()) {
                    baud_settle_until_ms_ = now + kBaudSettleMs;
                    baud_crc_at_settle_ = netlink_.crc_errors();
                    baud_oversize_at_settle_ = netlink_.oversize();
                }
            }

            if (baud_settle_until_ms_ != 0) {
                const bool noisy = netlink_.crc_errors() != baud_crc_at_settle_ ||
                                   netlink_.oversize() != baud_oversize_at_settle_;
                if (noisy) {
                    LOG_WARN("net", "baud tier unstable (crc +%lu, oversize +%lu), stepping down",
                             static_cast<unsigned long>(netlink_.crc_errors() - baud_crc_at_settle_),
                             static_cast<unsigned long>(netlink_.oversize() - baud_oversize_at_settle_));
                    baud_settle_until_ms_ = 0;
                    ready_since_ms_ = 0;
                    netlink_.demote_baud();
                } else if (now >= baud_settle_until_ms_) {
                    baud_settle_until_ms_ = 0;
                }
            }

            if (now - last_stats_ms_ >= kStatsPeriodMs) {
                netlink::LinkStats st{};
                if (netlink_.stats(st) == netlink::Status::Ok) {
                    kernel::rtos::CritSection cs;
                    status_.peer = st;
                    status_.peer_valid = true;
                }
                last_stats_ms_ = now;
            }
        } else {
            if (baud_settle_until_ms_ != 0) {
                LOG_WARN("net", "link dropped inside the baud settle window, stepping down");
                baud_settle_until_ms_ = 0;
                netlink_.demote_baud();
            }
            ready_since_ms_ = 0;
            last_stats_ms_ = 0;
        }

        sys_check_timeouts();
        update_status();
        update_default_netif();

        // SPI RX has no interrupt into this thread. A 5 ms sleep leaves ACKs
        // and Window frames sitting in the DMA ring.
        net_wake_.wait(1);
    }
}

} // namespace net
