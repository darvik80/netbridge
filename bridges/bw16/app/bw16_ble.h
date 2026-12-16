#ifndef BW16_BLE_H
#define BW16_BLE_H

#include <cstddef>
#include <cstdint>

#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"

#undef u8
#undef u16
#undef u32

#include "net_link_proto.h"

/**
 * @brief Host-driven BLE peripheral on the BW16 (AmebaD stack).
 *
 * The ESP host builds a GATT database through netlink CtrlOp::Ble* requests.
 * Values live in a cache here; Write/CCCD/connection events are queued for the
 * netlink task to forward as Evt frames.
 */
class Bw16Ble {
public:
    static constexpr uint8_t  kMaxServices = 4;
    static constexpr uint8_t  kMaxChars    = 12;
    static constexpr uint16_t kMaxValue    = 244;
    static constexpr uint8_t  kMaxAttrPerService = 48;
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

    /// Queue stack bring-up + advertise (runs off the netlink pump task).
    /// Returns false if a bring-up is already in flight or args invalid.
    bool request_adv_start(const uint8_t* name, uint8_t name_len, uint8_t flags) noexcept;
    /// Non-blocking: true once when bring-up finished; status via @p out.
    bool take_adv_result(netlink::Status& out) noexcept;

    void set_wake(void (*fn)(void*), void* ctx) noexcept
    {
        wake_fn_ = fn;
        wake_ctx_ = ctx;
    }

    // Ameba GAP / profile callbacks (C linkage wrappers call these).
    void on_gap_conn(uint8_t conn_id, bool connected, const uint8_t addr[6],
                     uint8_t addr_type, uint8_t reason) noexcept;
    void on_write(uint8_t service_id, uint16_t attrib_index, const uint8_t* data,
                  uint16_t len) noexcept;
    void on_cccd(uint8_t service_id, uint16_t attrib_index, uint16_t bits) noexcept;
    void on_read(uint8_t service_id, uint16_t attrib_index, uint16_t* length,
                 uint8_t** value) noexcept;

    static Bw16Ble* instance() noexcept { return self_; }

private:
    struct CharSlot {
        bool     used;
        uint8_t  service_slot;
        uint8_t  service_id;
        uint16_t value_attrib;
        uint16_t cccd_attrib;
        uint8_t  props;
        uint16_t max_len;
        uint16_t value_len;
        uint16_t cccd;
        uint8_t  uuid_len;
        uint8_t  uuid[16];
        uint8_t  value[kMaxValue];
    };

    struct ServiceSlot {
        bool     used;
        bool     registered;
        uint8_t  service_id;
        uint8_t  uuid_len;
        uint8_t  uuid[16];
        uint8_t  attr_count;
        // Opaque T_ATTRIB_APPL storage — sized for Ameba (28B); verified in .cpp.
        alignas(4) uint8_t attr_blob[kMaxAttrPerService * 32];
    };

    static constexpr uint8_t kEvtSlots = 8;
    static constexpr uint32_t kAttrApplSize = 32;

    static void gap_task_entry(void* arg) noexcept;
    static void worker_entry(void* arg) noexcept;
    void gap_task_run() noexcept;
    void worker_run() noexcept;
    void wake() noexcept;
    bool push_evt(const EvtMsg& msg) noexcept;
    CharSlot* find_char(uint16_t handle) noexcept;
    CharSlot* find_char_by_attrib(uint8_t service_id, uint16_t attrib) noexcept;
    netlink::Status register_pending_services() noexcept;
    netlink::Status start_stack_if_needed() noexcept;
    netlink::Status adv_start_locked(const uint8_t* name, uint8_t name_len,
                                     uint8_t flags) noexcept;
    void build_service_table(uint8_t svc_idx) noexcept;

    static Bw16Ble* self_;

    struct AdvJob {
        uint8_t name_len;
        uint8_t flags;
        uint8_t name[kMaxNameLen + 1];
    };

    QueueHandle_t evt_q_ = nullptr;
    QueueHandle_t job_q_ = nullptr;
    QueueHandle_t adv_done_q_ = nullptr;
    SemaphoreHandle_t lock_ = nullptr;
    TaskHandle_t gap_task_ = nullptr;
    TaskHandle_t worker_task_ = nullptr;

    void (*wake_fn_)(void*) = nullptr;
    void* wake_ctx_ = nullptr;

    volatile bool enabled_ = false;
    volatile bool stack_ready_ = false;
    volatile bool advertising_ = false;
    volatile bool connected_ = false;
    volatile uint8_t conn_id_ = 0;
    uint8_t peer_addr_[6]{};
    uint8_t peer_addr_type_ = 0;

    int8_t open_service_ = -1;
    uint8_t service_count_ = 0;
    uint8_t char_count_ = 0;
    bool db_frozen_ = false;

    ServiceSlot services_[kMaxServices]{};
    CharSlot chars_[kMaxChars]{};
};

#endif // BW16_BLE_H
