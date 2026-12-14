#ifndef BW16_WIFI_H
#define BW16_WIFI_H

#include <cstddef>
#include <cstdint>

// AmebaD SDK headers first: basic_types.h defines u8/u16/u32 as object-like
// macros that would rewrite the netlink Reader/Writer members.
#include "FreeRTOS.h"
#include "lwip_intf.h"
#include "lwip_netconf.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"
#include "wifi_conf.h"
#include "wifi_constants.h"
#include "wifi_structures.h"

#undef u8
#undef u16
#undef u32

#include "net_link_proto.h"

/**
 * @brief Wi-Fi station worker on the BW16/RTL8720DN.
 *
 * The AmebaD SDK starts lwIP and the STA interface from its own init thread.
 * This class waits for that stack and then owns every blocking Wi-Fi call in a
 * dedicated task, so the netlink task keeps its heartbeat deadlines: a join can
 * block for up to 20 s inside wifi_connect().
 *
 * The bridge polls snapshot() and collects scan results with take_scan().
 * Credentials live in RAM only; the driver persists the last successful join
 * in its own flash partition (FAST_CONNECT=1 in the SDK build).
 */
class Bw16Wifi {
public:
    /** @brief Largest scan result set on the wire (see CtrlOp::WifiScan). */
    static constexpr uint8_t kMaxScanAp   = 16;
    static constexpr size_t  kMaxScanWire = 1 + kMaxScanAp * (2 + 32);

    /** @brief Association state and credentials visible to the bridge task. */
    struct Snapshot {
        netlink::WifiState state;
        bool     configured;
        int8_t   rssi;
        uint8_t  channel;
        uint8_t  bssid[6];
        uint8_t  ssid_len;
        char     ssid[33];
        uint8_t  last_reason;
    };

    /** @brief Allocate the command queue and start the Wi-Fi task. */
    bool init() noexcept;

    /** @brief Store credentials and let the worker join in the background. */
    bool configure(const char* ssid, const char* pass) noexcept;

    /** @brief Join again with the stored credentials. */
    void request_connect() noexcept;
    /** @brief Drop the association and stop automatic reconnects. */
    void request_disconnect() noexcept;
    /** @brief Run one scan in the worker and publish the packed results. */
    void request_scan() noexcept;

    /** @brief true when the SDK Wi-Fi/lwIP stack is running. */
    bool stack_ready() const noexcept;
    /** @brief true when the station is associated. */
    bool connected() const noexcept;
    /** @brief true when an SSID was accepted through configure() since boot. */
    bool configured() const noexcept;

    /** @brief Consistent copy of the association state. */
    Snapshot snapshot() const noexcept;

    /** @brief Dotted-quad IPv4 addresses of the wlan0 netif (diagnostics only). */
    void ifinfo(uint8_t ip[16], uint8_t gw[16], uint8_t mask[16]) const noexcept;

    /**
     * @brief Dequeue the last scan result.
     *
     * @param[out] out  Receives the packed WifiScan payload.
     * @param[in]  cap  Capacity of @p out.
     * @param[out] len  Payload length.
     * @return 1 when a scan finished, -1 when it failed, 0 while none is pending.
     */
    int take_scan(uint8_t* out, size_t cap, uint16_t& len) noexcept;

private:
    enum class Cmd : uint8_t { ConnectCfg, Connect, Disconnect, Scan };

    struct ScanAp {
        int8_t  rssi;
        uint8_t len;
        char    ssid[32];
    };

    static constexpr uint32_t kRetryMs       = 5000u;
    static constexpr uint32_t kScanTimeoutMs = 15000u;
    static constexpr uint8_t  kCmdSlots      = 8;

    static void task_entry(void* arg) noexcept;
    static rtw_result_t scan_cb(rtw_scan_handler_result_t* result) noexcept;

    void run() noexcept;
    void handle_cmd(Cmd cmd) noexcept;
    void attempt_connect() noexcept;
    bool run_scan(uint32_t timeout_ms) noexcept;
    void pack_scan() noexcept;
    int32_t matched_security(const char* ssid, size_t len) const noexcept;

    void post(Cmd cmd) noexcept;

    QueueHandle_t      cmd_q_ = nullptr;
    SemaphoreHandle_t  scan_done_ = nullptr;

    volatile bool     configured_  = false;
    volatile bool     dropped_     = false;
    volatile bool     connecting_  = false;
    volatile uint32_t retry_at_ms_ = 0;
    volatile uint8_t  last_reason_ = 0;
    volatile uint8_t  ssid_len_    = 0;
    volatile uint8_t  pass_len_    = 0;
    char              ssid_[33]{};
    char              pass_[65]{};

    bool     security_known_ = false;
    uint32_t security_ = 0;

    ScanAp   scan_ap_[kMaxScanAp]{};
    uint32_t scan_security_[kMaxScanAp]{};
    uint8_t  scan_count_ = 0;

    bool     scan_ready_   = false;
    bool     scan_ok_      = false;
    uint16_t scan_out_len_ = 0;
    uint8_t  scan_out_[kMaxScanWire]{};
};

#endif // BW16_WIFI_H
