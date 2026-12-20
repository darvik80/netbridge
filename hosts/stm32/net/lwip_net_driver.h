#ifndef NET_LWIP_NET_DRIVER_H
#define NET_LWIP_NET_DRIVER_H

#include <cstdint>

#include "kernel/net_mux.h"
#include "kernel/rtos.h"
#include "lwip/ip_addr.h"
#include "lwip/netif.h"
#include "lwip/tcp.h"
#include "lwip/udp.h"
#include "net/lwip_netifs.h"
#include "net/net_link.h"
#include "netlink/net_link_proto.h"

namespace net {

/**
 * @brief lwIP 2.2 raw-API stack behind kernel::NetDriver, owned by the net thread.
 *
 * Two netifs exist: the Ethernet stub eth0 (link down until real hardware) and
 * the Wi-Fi bridge wl0, whose 802.3 frames travel over the netlink UART to an
 * ESP32-C3. lwIP runs with NO_SYS=1: every call, timer and callback happens on
 * the net thread; applet calls arrive as commands and are answered through a
 * completion event, while socket events are queued into a ring drained by the
 * app thread into NetMux.
 */
class LwipNetDriver final : public kernel::NetDriver {
public:
    static constexpr uint8_t  kMaxSockets = 8;    ///< Data sockets 0..7 (NetMux limit).
    static constexpr uint8_t  kEventCap   = 24;   ///< Queued accept/recv/close events.
    static constexpr uint16_t kChunkCap   = 256;  ///< Bytes per queued receive chunk.

    /** @brief Snapshot of Wi-Fi/link state for the console and control API. */
    struct Status {
        bool     netlink_ready;
        bool     associated;
        bool     has_ip;
        char     ip[16];
        char     ssid[33];
        uint8_t  bssid[6];
        int8_t   rssi;
        uint8_t  channel;
        uint32_t baud;
        uint32_t peer_version;
        bool     needs_provisioning;
        uint32_t rx_frames;
        uint32_t tx_frames;
        uint32_t crc_errors;
        uint32_t oversize;
        netlink::LinkStats peer;
        bool     peer_valid;
    };

    LwipNetDriver(kernel::rtos::Event& net_wake, kernel::rtos::Event& app_wake) noexcept;

    /** @brief Credentials pushed to the C3 at boot (pointers must outlive run()). */
    void set_wifi_creds(const char* ssid, const char* pass) noexcept
    {
        wifi_ssid_ = ssid;
        wifi_pass_ = pass;
    }

    /** @brief Called on the net thread when the stack gains or loses an IP. */
    void set_link_cb(void (*on_change)(bool up, const char* ip, void* ctx), void* ctx) noexcept
    {
        link_cb_ = on_change;
        link_ctx_ = ctx;
    }

    /** @brief Net thread body: lwIP init, netifs, DHCP, netlink and the command loop. */
    [[noreturn]] void run();

    /** @brief Drain queued accept/recv/close events into @p mux (app thread). */
    void drain_events(kernel::NetMux& mux) noexcept;

    /** @brief Print C3 log lines queued by the net thread (app thread). */
    void pump_peer_logs() noexcept;

    /** @brief Copy the current status snapshot. */
    void status(Status& out) const noexcept;

    /** @brief Ask the C3 to reconnect with stored credentials. */
    bool wifi_connect() noexcept;
    /** @brief Ask the C3 to drop the association. */
    bool wifi_disconnect() noexcept;

    /** @brief Hold inbound data frames while linkoutput is inside send_data(). */
    void begin_link_tx() noexcept;
    void end_link_tx() noexcept;
    void flush_deferred_rx() noexcept;

    //--- kernel::NetDriver control surface ---
    bool ctl_status(KernelNetCtlStatus& out) noexcept override;
    bool ctl_peer_mem(KernelPeerMem& out) noexcept override;
    bool ctl_wifi_connect() noexcept override { return wifi_connect(); }
    bool ctl_wifi_disconnect() noexcept override { return wifi_disconnect(); }
    bool ctl_ota_begin(uint32_t size, const uint8_t sha256[32]) noexcept override;
    bool ctl_ota_write(const uint8_t* data, uint32_t len) noexcept override;
    bool ctl_ota_end() noexcept override;
    void ctl_ota_abort() noexcept override;

    //--- kernel::NetDriver ---
    bool        is_up() const noexcept override;
    const char* ip() const noexcept override;
    uint32_t    link_speed() const noexcept override { return status_.baud; }
    uint8_t     max_sockets() const noexcept override { return kMaxSockets; }

    bool    start_server(uint16_t port) noexcept override;
    void    stop_server() noexcept override;
    bool    open_client(uint8_t id, KernelSockProto proto,
                        const char* host, uint16_t port) noexcept override;
    int32_t send(uint8_t id, const uint8_t* data, uint32_t len) noexcept override;
    void    close(uint8_t id) noexcept override;

private:
    enum class EvKind : uint8_t { Accept, Recv, FrameEnd, Close };

    struct RxEvent {
        EvKind   kind = EvKind::Close;
        uint8_t  conn = 0;
        uint16_t len  = 0;
        uint8_t  data[kChunkCap]{};
    };

    enum class CmdKind : uint8_t { None, Listen, StopListen, Connect, Send, Close,
                                   WifiConnect, WifiDisconnect,
                                   OtaBegin, OtaWrite, OtaEnd, OtaAbort };

    struct Cmd {
        CmdKind        kind = CmdKind::None;
        volatile bool  done = false;
        bool           ok = false;
        uint8_t        id = 0;
        KernelSockProto proto = KERNEL_PROTO_TCP;
        char           host[96]{};
        uint16_t       port = 0;
        const uint8_t* tx_data = nullptr;
        uint32_t       tx_len = 0;
    };

    struct Slot {
        tcp_pcb* tcp = nullptr;
        udp_pcb* udp = nullptr;
        bool     used = false;
    };

    struct DnsCtx {
        ip_addr_t       addr;
        volatile bool   done = false;
        volatile int8_t result = -1;
    };

    struct ConnectCtx {
        volatile bool done = false;
        volatile bool ok = false;
    };

    //--- commands (app thread -> net thread) ---
    bool run_cmd(Cmd& c) noexcept;
    void process_cmd() noexcept;
    bool cmd_connect(Cmd& c) noexcept;
    bool cmd_send(Cmd& c) noexcept;
    bool cmd_listen(uint16_t port) noexcept;
    void cmd_stop_listen() noexcept;
    void cmd_close(uint8_t id) noexcept;

    //--- lwIP helpers (net thread) ---
    void pump_all() noexcept;
    void sync_wifi_link() noexcept;
    bool resolve(const char* host, ip_addr_t& out) noexcept;
    bool tcp_open(uint8_t id, const char* host, uint16_t port) noexcept;
    bool udp_open(uint8_t id, const char* host, uint16_t port) noexcept;
    bool tcp_send_all(uint8_t id, const uint8_t* data, uint32_t len) noexcept;
    bool tcp_drain(uint8_t id, tcp_pcb* pcb) noexcept;
    int  alloc_inbound_id() noexcept;
    void free_slot(uint8_t id) noexcept;
    void tcp_error(uint8_t id, int err) noexcept;

    void push_event(EvKind kind, uint8_t conn, const uint8_t* data, uint16_t len) noexcept;
    bool pop_event(RxEvent& out) noexcept;
    bool ring_space(uint16_t events) const noexcept;

    void on_wifi(bool up) noexcept;
    void update_status() noexcept;
    void update_default_netif() noexcept;

    //--- event/callback trampolines ---
    static void s_data_in(const uint8_t* frame, uint32_t len, void* ctx) noexcept;
    static void s_pump(void* ctx) noexcept;
    static void s_wifi_cb(bool up, void* ctx) noexcept;
    static void s_dns_done(const char* name, const ip_addr_t* ip, void* arg) noexcept;
    static err_t s_connected(void* arg, tcp_pcb* pcb, err_t err) noexcept;
    static err_t s_accept(void* arg, tcp_pcb* newpcb, err_t err) noexcept;
    static err_t s_tcp_recv(void* arg, tcp_pcb* pcb, pbuf* p, err_t err) noexcept;
    static void s_tcp_err(void* arg, err_t err) noexcept;

    kernel::rtos::Event& net_wake_;
    kernel::rtos::Event& app_wake_;

    kernel::rtos::Mutex cmd_mutex_;
    kernel::rtos::Event  cmd_done_;
    Cmd* volatile        pending_cmd_ = nullptr;

    NetLink      netlink_;
    struct netif eth0_{};
    struct netif wl0_{};
    WifiLink     wifi_link_{};
    tcp_pcb*     listen_pcb_ = nullptr;
    Slot         slots_[kMaxSockets]{};
    uint16_t     in_use_mask_ = 0;

    DnsCtx       dns_ctx_{};
    ConnectCtx   connect_ctx_{};
    tcp_pcb*     connecting_pcb_ = nullptr;
    bool         connecting_ = false;

    bool         associated_ = false;
    bool         published_up_ = false;
    bool         fast_baud_tried_ = false;
    bool         dhcp_started_ = false;
    bool         boot_wifi_sent_ = false;
    bool         link_was_ready_ = false;
    uint32_t     ready_since_ms_ = 0;
    uint32_t     last_stats_ms_ = 0;
    uint32_t     wifi_retry_at_ms_ = 0;
    uint32_t     wifi_status_at_ms_ = 0;
    uint32_t     baud_settle_until_ms_ = 0;
    uint32_t     baud_crc_at_settle_ = 0;
    uint32_t     baud_oversize_at_settle_ = 0;

    const char*  wifi_ssid_ = nullptr;
    const char*  wifi_pass_ = nullptr;
    void       (*link_cb_)(bool, const char*, void*) = nullptr;
    void*        link_ctx_ = nullptr;

    mutable Status status_{};

    RxEvent          events_[kEventCap]{};
    volatile uint8_t ev_head_ = 0;
    volatile uint8_t ev_tail_ = 0;
    volatile uint8_t ev_count_ = 0;

    uint8_t  udp_mask_ = 0;
    static constexpr uint16_t kMaxUdpDgram = 1200;
    uint8_t  udp_buf_[kMaxUdpDgram]{};
    uint16_t udp_len_ = 0;
    int8_t   udp_conn_ = -1;
};

/** @brief Driver used by the KernelNetApi binding and the console control API. */
LwipNetDriver& lwip_driver() noexcept;

} // namespace net

#endif
