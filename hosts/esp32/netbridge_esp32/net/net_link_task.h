#ifndef NETBRIDGE_NET_LINK_TASK_H
#define NETBRIDGE_NET_LINK_TASK_H

#include <cstdint>

#include "esp_netif.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "net/net_link.h"

namespace net {

/**
 * @brief Runs NetLink on its own task and bridges it to lwIP through esp_netif.
 *
 * The protocol engine is single-threaded: the link task owns the decoder and
 * the control correlation. Everything else talks to it through queues:
 *
 *  - lwIP transmit callbacks copy the frame into a static slot and return at
 *    once; the link task sends the slots in order and blocks only itself while
 *    it waits for peer credit;
 *  - control calls (Wi-Fi, stats, OTA, baud steps) are queued as commands and
 *    answered through a completion semaphore, so they may be called from any
 *    application task, one at a time;
 *  - received frames are copied into an RX pool slot whose ownership passes to
 *    lwIP and returns to the pool through the driver's free callback.
 *
 * The netif is an Ethernet-style interface carrying bridged 802.3 frames. It
 * follows the bridge's association: Evt Up brings the interface up and starts
 * DHCP, Evt Down or link silence takes it down.
 */
class NetLinkTask {
public:
    NetLinkTask() noexcept = default;
    NetLinkTask(const NetLinkTask&) = delete;
    NetLinkTask& operator=(const NetLinkTask&) = delete;

    /**
     * @brief Create the task, the pools and the netif; waits for the netif.
     * @param task_priority FreeRTOS priority of the link task.
     * @param stack_bytes   Stack size of the link task.
     */
    bool start(uint32_t task_priority = 20, uint32_t stack_bytes = 5120) noexcept;

    /** @brief Stop the task and destroy the netif. */
    void stop() noexcept;

    /** @brief esp_netif instance carrying bridged frames (nullptr before start). */
    esp_netif_t* netif() const noexcept { return netif_; }

    /** @brief true once HELLO/ACK completed and heartbeats flow. */
    bool ready() const noexcept { return ready_; }

    /** @brief Last negotiated line rate in bit/s (SPI: the fixed SCK rate). */
    uint32_t baud() const noexcept { return baud_; }

    /** @brief Bytes the bridge currently lets us send (diagnostics). */
    uint16_t tx_credit() const noexcept { return credit_; }

    /** @brief Last Wi-Fi report (zeroed until the first association). */
    NetLink::WifiUp wifi_up() const noexcept;

    /** @brief Queue one 802.3 frame for the link (thread-safe, never blocks). */
    bool send_frame(const uint8_t* frame, uint32_t len) noexcept;

    /** @brief Ask the bridge to join @p ssid; @p save persists it in bridge NVS. */
    netlink::Status wifi_config(const char* ssid, const char* pass, bool save) noexcept;
    /** @brief Reconnect using the credentials the bridge already holds. */
    netlink::Status wifi_connect() noexcept;
    /** @brief Drop the Wi-Fi association. */
    netlink::Status wifi_disconnect() noexcept;

    /** @brief true when the peer advertised kFeatureBle. */
    bool peer_has_ble() const noexcept { return peer_has_ble_; }

    netlink::Status ble_enable() noexcept;
    netlink::Status ble_disable() noexcept;
    netlink::Status ble_adv_start(const char* name, uint8_t flags = 0) noexcept;
    netlink::Status ble_adv_stop() noexcept;
    netlink::Status ble_gatt_clear() noexcept;
    netlink::Status ble_gatt_add_service(const uint8_t* uuid, uint8_t uuid_len) noexcept;
    netlink::Status ble_gatt_add_char(const uint8_t* uuid, uint8_t uuid_len, uint8_t props,
                                      uint16_t max_len, uint16_t& handle_out) noexcept;
    netlink::Status ble_gatt_set_value(uint16_t handle, const uint8_t* data,
                                       uint16_t len) noexcept;
    netlink::Status ble_notify(uint16_t handle, const uint8_t* data, uint16_t len) noexcept;
    netlink::Status ble_disconnect() noexcept;
    netlink::Status ble_status(netlink::BleStatusReply& out) noexcept;

    /** @brief BLE event callback (invoked on the link task). */
    void set_ble_cb(NetLink::BleCb fn, void* ctx) noexcept;

    /** @brief Fetch the bridge's link statistics. */
    netlink::Status stats(netlink::LinkStats& out) noexcept;

    /** @brief Begin a bridge firmware update of @p size bytes with SHA-256 @p sha256. */
    netlink::Status ota_begin(uint32_t size, const uint8_t sha256[32]) noexcept;
    /** @brief Send one image chunk (<= 1520 bytes); blocks until it is queued on the wire. */
    bool ota_write(const uint8_t* data, uint16_t len) noexcept;
    /** @brief Finish the image; the bridge verifies it and restarts. */
    netlink::Status ota_end() noexcept;
    /** @brief Discard the partial image. */
    netlink::Status ota_abort() noexcept;

    /** @brief Walk the baud ladder from the best remaining tier downwards (UART only). */
    bool upgrade_baud() noexcept;

    /** @brief Drop one ladder tier after the link proved unstable at this rate. */
    void demote_baud() noexcept;

private:
    enum class CmdType : uint8_t {
        WifiConfig,
        WifiConnect,
        WifiDisconnect,
        Stats,
        OtaBegin,
        OtaWrite,
        OtaEnd,
        OtaAbort,
        BaudUpgrade,
        BaudDemote,
        BleEnable,
        BleDisable,
        BleAdvStart,
        BleAdvStop,
        BleGattClear,
        BleGattAddService,
        BleGattAddChar,
        BleGattSetValue,
        BleNotify,
        BleDisconnect,
        BleStatus,
    };

    struct Command {
        CmdType        type;
        bool           save;
        uint16_t       seq;
        const uint8_t* data;
        uint16_t       len;
        uint32_t       size;
        uint8_t        sha[32];
        char           ssid[33];
        char           pass[65];
        uint8_t        uuid[16];
        uint8_t        uuid_len;
        uint8_t        props;
        uint8_t        flags;
        uint16_t       handle;
        uint16_t       max_len;
        uint16_t*      handle_out;
        netlink::BleStatusReply* ble_status_out;
    };

    static constexpr int    kTxSlots = 8;
    static constexpr int    kRxSlots = 8;
    static constexpr size_t kFrameMax = 1520;

    struct TxSlot {
        uint16_t len;
        uint8_t  data[kFrameMax];
    };

    struct RxSlot {
        alignas(4) uint8_t data[kFrameMax];
    };

    struct NetifGlue {
        esp_netif_driver_base_t base;
        NetLinkTask*            owner;
        uint8_t                 mac[6];
    };

    static void task_entry(void* arg) noexcept;
    void run() noexcept;

    static void rx_sink(const uint8_t* frame, uint32_t len, void* ctx) noexcept;
    static void wifi_cb(bool up, void* ctx) noexcept;
    static void ble_cb(const NetLink::BleEvt& ev, void* ctx) noexcept;
    static esp_err_t transmit_cb(void* h, void* buffer, size_t len) noexcept;
    static esp_err_t transmit_wrap_cb(void* h, void* buffer, size_t len, void* eb) noexcept;
    static void rx_free_cb(void* h, void* buffer) noexcept;
    static esp_err_t post_attach_cb(esp_netif_t* esp_netif, void* h) noexcept;

    void on_rx(const uint8_t* frame, uint32_t len) noexcept;
    void on_wifi(bool up) noexcept;
    void drain_tx() noexcept;
    bool queue_tx(const uint8_t* frame, uint32_t len) noexcept;
    void handle_command(Command& cmd) noexcept;
    netlink::Status submit(Command& cmd) noexcept;
    bool build_netif() noexcept;

    NetLink        link_;
    esp_netif_t*   netif_ = nullptr;
    NetifGlue      glue_{};

    TxSlot         tx_pool_[kTxSlots]{};
    RxSlot         rx_pool_[kRxSlots]{};
    QueueHandle_t  tx_free_ = nullptr;
    QueueHandle_t  tx_ready_ = nullptr;
    QueueHandle_t  rx_free_ = nullptr;
    QueueHandle_t  cmd_q_ = nullptr;
    SemaphoreHandle_t cmd_done_ = nullptr;
    SemaphoreHandle_t started_ = nullptr;
    SemaphoreHandle_t api_mu_ = nullptr;

    TaskHandle_t   task_ = nullptr;
    volatile bool  running_ = false;
    volatile bool  stop_req_ = false;
    volatile bool  ready_ = false;
    volatile bool  peer_has_ble_ = false;
    volatile uint32_t baud_ = 0;
    volatile uint16_t credit_ = 0;

    mutable portMUX_TYPE wifi_mux_ = portMUX_INITIALIZER_UNLOCKED;
    mutable NetLink::WifiUp wifi_up_{};

    NetLink::BleCb ble_user_cb_ = nullptr;
    void*          ble_user_ctx_ = nullptr;

    netlink::Status  last_status_ = netlink::Status::Timeout;
    netlink::LinkStats last_stats_{};
    uint16_t         next_seq_ = 0;
    volatile uint16_t done_seq_ = 0;
    uint32_t         rx_drops_ = 0;
};

} // namespace net

#endif
