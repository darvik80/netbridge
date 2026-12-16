#ifndef BRIDGE_BLE_H
#define BRIDGE_BLE_H

#include <cstddef>
#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "netlink/net_link_proto.h"

/**
 * @brief Host-driven BLE peripheral on the ESP32-C3 (NimBLE).
 *
 * Same netlink CtrlOp::Ble* contract as BW16 Bw16Ble: the ESP host builds the
 * GATT DB; values live in a cache here; Write/CCCD/connection events are
 * queued for the bridge task to forward as Evt frames.
 */
class BridgeBle {
public:
    static constexpr uint8_t  kMaxServices = 4;
    static constexpr uint8_t  kMaxChars    = 12;
    static constexpr uint16_t kMaxValue    = 244;
    static constexpr uint8_t  kMaxNameLen  = 20;

    enum class HostEvt : uint8_t {
        Connected    = 1,
        Disconnected = 2,
        Write        = 3,
        Cccd         = 4,
    };

    struct EvtMsg {
        HostEvt  type;
        uint16_t handle;
        uint16_t cccd;
        uint8_t  addr[6];
        uint8_t  addr_type;
        uint16_t data_len;
        uint8_t  data[kMaxValue];
    };

    bool init() noexcept;

    /** @brief Start NimBLE if needed (no advertising). */
    netlink::Status ensure_stack() noexcept;

    /** @brief true after NimBLE host sync. */
    bool stack_ready() const noexcept { return stack_ready_; }

    netlink::Status enable() noexcept;
    netlink::Status disable() noexcept;
    netlink::Status adv_start(const uint8_t* name, uint8_t name_len, uint8_t flags) noexcept;
    netlink::Status adv_stop() noexcept;
    netlink::Status gatt_clear() noexcept;
    netlink::Status gatt_add_service(const uint8_t* uuid, uint8_t uuid_len) noexcept;
    netlink::Status gatt_add_char(const uint8_t* uuid, uint8_t uuid_len, uint8_t props,
                                  uint16_t max_len, uint16_t& handle_out) noexcept;
    netlink::Status gatt_set_value(uint16_t handle, const uint8_t* data, uint16_t len) noexcept;
    netlink::Status notify(uint16_t handle, const uint8_t* data, uint16_t len) noexcept;
    netlink::Status disconnect() noexcept;
    void status(netlink::BleStatusReply& out) const noexcept;

    bool take_evt(EvtMsg& out) noexcept;

    /// Queue stack bring-up + advertise (off the netlink pump task).
    bool request_adv_start(const uint8_t* name, uint8_t name_len, uint8_t flags) noexcept;
    bool take_adv_result(netlink::Status& out) noexcept;

    void set_wake(void (*fn)(void*), void* ctx) noexcept
    {
        wake_fn_ = fn;
        wake_ctx_ = ctx;
    }

    static BridgeBle* instance() noexcept { return self_; }

private:
    struct CharSlot {
        bool     used = false;
        uint8_t  service_slot = 0;
        uint8_t  props = 0;
        uint8_t  uuid_len = 0;
        uint8_t  uuid[16]{};
        uint16_t max_len = 0;
        uint16_t value_len = 0;
        uint16_t cccd = 0;
        uint16_t val_handle = 0; ///< NimBLE attr handle after registration.
        uint8_t  value[kMaxValue]{};
    };

    struct ServiceSlot {
        bool    used = false;
        uint8_t uuid_len = 0;
        uint8_t uuid[16]{};
    };

    static constexpr uint8_t kEvtSlots = 8;

    struct AdvJob {
        uint8_t name_len;
        uint8_t flags;
        uint8_t name[kMaxNameLen + 1];
    };

    static void worker_entry(void* arg) noexcept;
    static void host_task(void* param);
    static void on_reset(int reason);
    static void on_sync();
    static int gap_event(struct ble_gap_event* event, void* arg);
    static int gatt_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt* ctxt,
                           void* arg);

    void worker_run() noexcept;
    void wake() noexcept;
    bool push_evt(const EvtMsg& msg) noexcept;
    CharSlot* find_char(uint16_t handle) noexcept;
    CharSlot* find_char_by_val_handle(uint16_t val_handle) noexcept;
    netlink::Status start_stack_if_needed() noexcept;
    netlink::Status register_gatt() noexcept;
    netlink::Status adv_start_locked(const uint8_t* name, uint8_t name_len,
                                     uint8_t flags) noexcept;
    netlink::Status start_advertising() noexcept;

    static BridgeBle* self_;

    QueueHandle_t evt_q_ = nullptr;
    QueueHandle_t job_q_ = nullptr;
    QueueHandle_t adv_done_q_ = nullptr;
    SemaphoreHandle_t lock_ = nullptr;
    SemaphoreHandle_t synced_ = nullptr;
    TaskHandle_t worker_task_ = nullptr;

    void (*wake_fn_)(void*) = nullptr;
    void* wake_ctx_ = nullptr;

    volatile bool enabled_ = false;
    volatile bool stack_ready_ = false;
    volatile bool advertising_ = false;
    volatile bool connected_ = false;
    volatile bool want_adv_ = false;
    uint16_t conn_handle_ = 0xFFFF;
    uint8_t own_addr_type_ = 0;
    uint8_t peer_addr_[6]{};
    uint8_t peer_addr_type_ = 0;
    char adv_name_[kMaxNameLen + 1]{};

    int8_t open_service_ = -1;
    uint8_t service_count_ = 0;
    uint8_t char_count_ = 0;
    bool db_frozen_ = false;
    bool gatt_registered_ = false;

    ServiceSlot services_[kMaxServices]{};
    CharSlot chars_[kMaxChars]{};
};

#endif // BRIDGE_BLE_H
