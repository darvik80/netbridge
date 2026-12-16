#include "bw16_ble.h"

#include <cstring>

#include "platform_opts_bt.h"

#if defined(CONFIG_BT) && CONFIG_BT
#include <app_msg.h>
#include <bte.h>
#include <gap.h>
#include <gap_adv.h>
#include <gap_bond_le.h>
#include <gap_conn_le.h>
#include <gap_msg.h>
#include <gap_config.h>
#include <gap_le.h>
#include <os_msg.h>
#include <os_task.h>
#include <profile_server.h>
#include <gatt.h>
#include <trace_app.h>
#include "wifi_conf.h"
#include "rtk_coex.h"

static_assert(sizeof(T_ATTRIB_APPL) <= Bw16Ble::kAttrApplSize,
              "T_ATTRIB_APPL grew — bump ServiceSlot::attr_blob");
#endif

Bw16Ble* Bw16Ble::self_ = nullptr;

namespace {

#if defined(CONFIG_BT) && CONFIG_BT
constexpr uint16_t kAdvIntMin = 320; // 200 ms
constexpr uint16_t kAdvIntMax = 352; // 220 ms
constexpr uint8_t kMaxGapMsg = 0x20;
constexpr uint8_t kMaxIoMsg = 0x20;

void* g_evt_q = nullptr;
void* g_io_q = nullptr;

T_APP_RESULT host_gatt_read_cb(uint8_t /*conn_id*/, T_SERVER_ID service_id,
                               uint16_t attrib_index, uint16_t /*offset*/,
                               uint16_t* p_length, uint8_t** pp_value)
{
    Bw16Ble* ble = Bw16Ble::instance();
    if (!ble || !p_length || !pp_value) return APP_RESULT_APP_ERR;
    ble->on_read(service_id, attrib_index, p_length, pp_value);
    return APP_RESULT_SUCCESS;
}

T_APP_RESULT host_gatt_write_cb(uint8_t /*conn_id*/, T_SERVER_ID service_id,
                                uint16_t attrib_index, T_WRITE_TYPE /*write_type*/,
                                uint16_t length, uint8_t* p_value,
                                P_FUN_WRITE_IND_POST_PROC* /*post*/)
{
    Bw16Ble* ble = Bw16Ble::instance();
    if (!ble || !p_value) return APP_RESULT_APP_ERR;
    ble->on_write(service_id, attrib_index, p_value, length);
    return APP_RESULT_SUCCESS;
}

void host_gatt_cccd_cb(uint8_t /*conn_id*/, T_SERVER_ID service_id,
                       uint16_t attrib_index, uint16_t ccc_bits)
{
    Bw16Ble* ble = Bw16Ble::instance();
    if (ble) ble->on_cccd(service_id, attrib_index, ccc_bits);
}

const T_FUN_GATT_SERVICE_CBS kHostGattCbs = {
    host_gatt_read_cb,
    host_gatt_write_cb,
    host_gatt_cccd_cb,
};

// Conn state arrives via IO_MSG_TYPE_BT_STATUS / gap_handle_msg, not T_LE_CB_DATA.
T_APP_RESULT host_gap_cb(uint8_t /*cb_type*/, void* /*p_cb_data*/)
{
    return APP_RESULT_SUCCESS;
}

void handle_gap_io_msg(T_IO_MSG* p_gap_msg)
{
    Bw16Ble* ble = Bw16Ble::instance();
    if (!ble || !p_gap_msg) return;

    T_LE_GAP_MSG gap_msg;
    memcpy(&gap_msg, &p_gap_msg->u.param, sizeof(p_gap_msg->u.param));

    switch (p_gap_msg->subtype) {
    case GAP_MSG_LE_CONN_STATE_CHANGE: {
        const uint8_t conn_id = gap_msg.msg_data.gap_conn_state_change.conn_id;
        const auto new_state =
            static_cast<T_GAP_CONN_STATE>(gap_msg.msg_data.gap_conn_state_change.new_state);
        const uint8_t cause =
            static_cast<uint8_t>(gap_msg.msg_data.gap_conn_state_change.disc_cause);
        uint8_t addr[6]{};
        uint8_t addr_type = 0;
        if (new_state == GAP_CONN_STATE_CONNECTED) {
            le_get_conn_addr(conn_id, addr, &addr_type);
            ble->on_gap_conn(conn_id, true, addr, addr_type, 0);
        } else if (new_state == GAP_CONN_STATE_DISCONNECTED) {
            ble->on_gap_conn(conn_id, false, addr, 0, cause);
        }
        break;
    }
    default:
        break;
    }
}

void fill_uuid16(T_ATTRIB_APPL& a, uint16_t uuid, uint16_t flags, uint16_t vlen,
                 const void* ctx, uint32_t perm)
{
    memset(&a, 0, sizeof a);
    a.flags = flags;
    a.type_value[0] = LO_WORD(uuid);
    a.type_value[1] = HI_WORD(uuid);
    a.value_len = vlen;
    a.p_value_context = const_cast<void*>(ctx);
    a.permissions = perm;
}

void fill_uuid128(T_ATTRIB_APPL& a, const uint8_t uuid[16], uint16_t flags,
                  uint16_t vlen, const void* ctx, uint32_t perm)
{
    memset(&a, 0, sizeof a);
    a.flags = static_cast<uint16_t>(flags | ATTRIB_FLAG_UUID_128BIT);
    memcpy(a.type_value, uuid, 16);
    a.value_len = vlen;
    a.p_value_context = const_cast<void*>(ctx);
    a.permissions = perm;
}

uint8_t props_to_gatt(uint8_t props)
{
    uint8_t g = 0;
    if (props & netlink::kBlePropRead) g |= GATT_CHAR_PROP_READ;
    if (props & netlink::kBlePropWrite) g |= GATT_CHAR_PROP_WRITE;
    if (props & netlink::kBlePropWriteNr) g |= GATT_CHAR_PROP_WRITE_NO_RSP;
    if (props & netlink::kBlePropNotify) g |= GATT_CHAR_PROP_NOTIFY;
    if (props & netlink::kBlePropIndicate) g |= GATT_CHAR_PROP_INDICATE;
    return g;
}
#endif // CONFIG_BT

} // namespace

bool Bw16Ble::init() noexcept
{
    if (self_ && self_ != this) return false;
    self_ = this;
    lock_ = xSemaphoreCreateMutex();
    evt_q_ = xQueueCreate(kEvtSlots, sizeof(EvtMsg));
    job_q_ = xQueueCreate(2, sizeof(AdvJob));
    adv_done_q_ = xQueueCreate(2, sizeof(netlink::Status));
    if (!lock_ || !evt_q_ || !job_q_ || !adv_done_q_) return false;
    if (xTaskCreate(&Bw16Ble::worker_entry, "bw16.ble.w", 2048, this,
                    tskIDLE_PRIORITY + 2, &worker_task_) != pdPASS) {
        return false;
    }
    return true;
}

void Bw16Ble::worker_entry(void* arg) noexcept
{
    static_cast<Bw16Ble*>(arg)->worker_run();
}

void Bw16Ble::worker_run() noexcept
{
    AdvJob job{};
    for (;;) {
        if (xQueueReceive(job_q_, &job, portMAX_DELAY) != pdTRUE) continue;
        const netlink::Status st = adv_start_locked(job.name, job.name_len, job.flags);
        (void)xQueueSend(adv_done_q_, &st, 0);
        wake();
    }
}

bool Bw16Ble::request_adv_start(const uint8_t* name, uint8_t name_len, uint8_t flags) noexcept
{
    if (!job_q_) return false;
    if (name_len > kMaxNameLen) return false;
    AdvJob job{};
    job.name_len = name_len;
    job.flags = flags;
    if (name && name_len > 0) memcpy(job.name, name, name_len);
    job.name[name_len] = '\0';
    return xQueueSend(job_q_, &job, 0) == pdTRUE;
}

bool Bw16Ble::take_adv_result(netlink::Status& out) noexcept
{
    if (!adv_done_q_) return false;
    return xQueueReceive(adv_done_q_, &out, 0) == pdTRUE;
}

void Bw16Ble::wake() noexcept
{
    if (wake_fn_) wake_fn_(wake_ctx_);
}

bool Bw16Ble::push_evt(const EvtMsg& msg) noexcept
{
    if (!evt_q_) return false;
    if (xQueueSend(evt_q_, &msg, 0) != pdTRUE) return false;
    wake();
    return true;
}

bool Bw16Ble::take_evt(EvtMsg& out) noexcept
{
    if (!evt_q_) return false;
    return xQueueReceive(evt_q_, &out, 0) == pdTRUE;
}

Bw16Ble::CharSlot* Bw16Ble::find_char(uint16_t handle) noexcept
{
    if (handle == 0 || handle > kMaxChars) return nullptr;
    CharSlot& c = chars_[handle - 1];
    return c.used ? &c : nullptr;
}

Bw16Ble::CharSlot* Bw16Ble::find_char_by_attrib(uint8_t service_id, uint16_t attrib) noexcept
{
    for (uint8_t i = 0; i < kMaxChars; ++i) {
        CharSlot& c = chars_[i];
        if (!c.used) continue;
        if (c.service_id == service_id &&
            (c.value_attrib == attrib || c.cccd_attrib == attrib)) {
            return &c;
        }
    }
    return nullptr;
}

void Bw16Ble::status(netlink::BleStatusReply& out) const noexcept
{
    out = {};
    out.enabled = enabled_ ? 1 : 0;
    out.advertising = advertising_ ? 1 : 0;
    out.connected = connected_ ? 1 : 0;
    out.addr_type = peer_addr_type_;
    memcpy(out.peer_addr, peer_addr_, 6);
    out.char_count = char_count_;
}

netlink::Status Bw16Ble::gatt_clear() noexcept
{
    if (db_frozen_ || advertising_ || connected_) return netlink::Status::BadState;
    service_count_ = 0;
    char_count_ = 0;
    open_service_ = -1;
    memset(services_, 0, sizeof services_);
    memset(chars_, 0, sizeof chars_);
    return netlink::Status::Ok;
}

netlink::Status Bw16Ble::gatt_add_service(const uint8_t* uuid, uint8_t uuid_len) noexcept
{
    if (!enabled_) return netlink::Status::BadState;
    if (db_frozen_) return netlink::Status::BadState;
    if (!uuid || (uuid_len != netlink::kBleUuid16 && uuid_len != netlink::kBleUuid128)) {
        return netlink::Status::Invalid;
    }
    if (service_count_ >= kMaxServices) return netlink::Status::NoMemory;
    ServiceSlot& s = services_[service_count_];
    s = {};
    s.used = true;
    s.uuid_len = uuid_len;
    memcpy(s.uuid, uuid, uuid_len);
    open_service_ = static_cast<int8_t>(service_count_);
    ++service_count_;
    return netlink::Status::Ok;
}

netlink::Status Bw16Ble::gatt_add_char(const uint8_t* uuid, uint8_t uuid_len, uint8_t props,
                                       uint16_t max_len, uint16_t& handle_out) noexcept
{
    handle_out = 0;
    if (!enabled_ || db_frozen_) return netlink::Status::BadState;
    if (open_service_ < 0) return netlink::Status::BadState;
    if (!uuid || (uuid_len != netlink::kBleUuid16 && uuid_len != netlink::kBleUuid128)) {
        return netlink::Status::Invalid;
    }
    if (props == 0 || max_len == 0 || max_len > kMaxValue) return netlink::Status::Invalid;
    if (char_count_ >= kMaxChars) return netlink::Status::NoMemory;

    CharSlot& c = chars_[char_count_];
    c = {};
    c.used = true;
    c.service_slot = static_cast<uint8_t>(open_service_);
    c.props = props;
    c.max_len = max_len;
    c.uuid_len = uuid_len;
    memcpy(c.uuid, uuid, uuid_len);
    handle_out = static_cast<uint16_t>(char_count_ + 1);
    ++char_count_;
    return netlink::Status::Ok;
}

netlink::Status Bw16Ble::gatt_set_value(uint16_t handle, const uint8_t* data,
                                        uint16_t len) noexcept
{
    CharSlot* c = find_char(handle);
    if (!c) return netlink::Status::Invalid;
    if (!data && len > 0) return netlink::Status::Invalid;
    if (len > c->max_len) return netlink::Status::Invalid;
    if (lock_) xSemaphoreTake(lock_, portMAX_DELAY);
    if (len > 0) memcpy(c->value, data, len);
    c->value_len = len;
    if (lock_) xSemaphoreGive(lock_);
    return netlink::Status::Ok;
}

void Bw16Ble::on_read(uint8_t service_id, uint16_t attrib_index, uint16_t* length,
                      uint8_t** value) noexcept
{
    CharSlot* c = find_char_by_attrib(service_id, attrib_index);
    if (!c || !length || !value) {
        if (length) *length = 0;
        return;
    }
    *length = c->value_len;
    *value = c->value;
}

void Bw16Ble::on_write(uint8_t service_id, uint16_t attrib_index, const uint8_t* data,
                       uint16_t len) noexcept
{
    CharSlot* c = find_char_by_attrib(service_id, attrib_index);
    if (!c || !data) return;
    if (len > c->max_len) len = c->max_len;
    if (lock_) xSemaphoreTake(lock_, portMAX_DELAY);
    memcpy(c->value, data, len);
    c->value_len = len;
    if (lock_) xSemaphoreGive(lock_);

    EvtMsg msg{};
    msg.type = HostEvt::Write;
    msg.handle = static_cast<uint16_t>((c - chars_) + 1);
    msg.data_len = len;
    memcpy(msg.data, data, len);
    push_evt(msg);
}

void Bw16Ble::on_cccd(uint8_t service_id, uint16_t attrib_index, uint16_t bits) noexcept
{
    CharSlot* c = find_char_by_attrib(service_id, attrib_index);
    if (!c) return;
    c->cccd = bits;
    EvtMsg msg{};
    msg.type = HostEvt::Cccd;
    msg.handle = static_cast<uint16_t>((c - chars_) + 1);
    msg.cccd = bits;
    push_evt(msg);
}

void Bw16Ble::on_gap_conn(uint8_t conn_id, bool connected, const uint8_t addr[6],
                          uint8_t addr_type, uint8_t reason) noexcept
{
    conn_id_ = conn_id;
    connected_ = connected;
    if (connected) {
        advertising_ = false;
        peer_addr_type_ = addr_type;
        if (addr) memcpy(peer_addr_, addr, 6);
        EvtMsg msg{};
        msg.type = HostEvt::Connected;
        msg.addr_type = addr_type;
        if (addr) memcpy(msg.addr, addr, 6);
        push_evt(msg);
    } else {
        memset(peer_addr_, 0, 6);
        peer_addr_type_ = 0;
        EvtMsg msg{};
        msg.type = HostEvt::Disconnected;
        msg.data[0] = reason;
        msg.data_len = 1;
        push_evt(msg);
    }
}

#if defined(CONFIG_BT) && CONFIG_BT

void Bw16Ble::build_service_table(uint8_t svc_idx) noexcept
{
    ServiceSlot& s = services_[svc_idx];
    auto* tbl = reinterpret_cast<T_ATTRIB_APPL*>(s.attr_blob);
    uint8_t n = 0;

    // Primary service declaration
    if (s.uuid_len == netlink::kBleUuid16) {
        const uint16_t uuid = static_cast<uint16_t>(s.uuid[0] | (s.uuid[1] << 8));
        fill_uuid16(tbl[n], GATT_UUID_PRIMARY_SERVICE,
                    ATTRIB_FLAG_VALUE_INCL | ATTRIB_FLAG_LE, UUID_16BIT_SIZE,
                    nullptr, GATT_PERM_READ);
        tbl[n].type_value[2] = LO_WORD(uuid);
        tbl[n].type_value[3] = HI_WORD(uuid);
        ++n;
    } else {
        fill_uuid128(tbl[n], s.uuid, ATTRIB_FLAG_VALUE_INCL | ATTRIB_FLAG_LE,
                     UUID_128BIT_SIZE, nullptr, GATT_PERM_READ);
        // For 128-bit service UUID with VALUE_INCL the UUID follows — Ameba uses
        // ATTRIB_FLAG_UUID_128BIT on the declaration itself in some samples.
        // Use VOID + context pointing at uuid for portability:
        memset(&tbl[n], 0, sizeof tbl[n]);
        tbl[n].flags = ATTRIB_FLAG_LE | ATTRIB_FLAG_VOID;
        tbl[n].type_value[0] = LO_WORD(GATT_UUID_PRIMARY_SERVICE);
        tbl[n].type_value[1] = HI_WORD(GATT_UUID_PRIMARY_SERVICE);
        tbl[n].value_len = UUID_128BIT_SIZE;
        tbl[n].p_value_context = s.uuid;
        tbl[n].permissions = GATT_PERM_READ;
        ++n;
    }

    for (uint8_t i = 0; i < kMaxChars; ++i) {
        CharSlot& c = chars_[i];
        if (!c.used || c.service_slot != svc_idx) continue;
        if (n + 4 > kMaxAttrPerService) break;

        const uint8_t gprop = props_to_gatt(c.props);
        fill_uuid16(tbl[n], GATT_UUID_CHARACTERISTIC, ATTRIB_FLAG_VALUE_INCL, 1,
                    nullptr, GATT_PERM_READ);
        tbl[n].type_value[2] = gprop;
        ++n;

        uint32_t perm = 0;
        if (c.props & netlink::kBlePropRead) perm |= GATT_PERM_READ;
        if (c.props & (netlink::kBlePropWrite | netlink::kBlePropWriteNr)) {
            perm |= GATT_PERM_WRITE;
        }
        if (c.props & (netlink::kBlePropNotify | netlink::kBlePropIndicate)) {
            perm |= GATT_PERM_NOTIF_IND;
        }

        c.value_attrib = n;
        if (c.uuid_len == netlink::kBleUuid16) {
            const uint16_t uuid = static_cast<uint16_t>(c.uuid[0] | (c.uuid[1] << 8));
            fill_uuid16(tbl[n], uuid, ATTRIB_FLAG_VALUE_APPL, 0, nullptr, perm);
        } else {
            fill_uuid128(tbl[n], c.uuid, ATTRIB_FLAG_VALUE_APPL, 0, nullptr, perm);
        }
        ++n;

        if (c.props & (netlink::kBlePropNotify | netlink::kBlePropIndicate)) {
            c.cccd_attrib = n;
            fill_uuid16(tbl[n], GATT_UUID_CHAR_CLIENT_CONFIG,
                        ATTRIB_FLAG_VALUE_INCL | ATTRIB_FLAG_CCCD_APPL, 2,
                        nullptr, GATT_PERM_READ | GATT_PERM_WRITE);
            ++n;
        }
    }
    s.attr_count = n;
}

netlink::Status Bw16Ble::register_pending_services() noexcept
{
    if (service_count_ == 0) return netlink::Status::Invalid;
    server_init(static_cast<uint8_t>(service_count_ + 2)); // + GAP/GATT builtin margin
    for (uint8_t i = 0; i < service_count_; ++i) {
        ServiceSlot& s = services_[i];
        if (!s.used || s.registered) continue;
        build_service_table(i);
        T_SERVER_ID sid = 0;
        auto* tbl = reinterpret_cast<T_ATTRIB_APPL*>(s.attr_blob);
        if (!server_add_service(&sid, reinterpret_cast<uint8_t*>(tbl),
                               static_cast<uint16_t>(s.attr_count * sizeof(T_ATTRIB_APPL)),
                               kHostGattCbs)) {
            return netlink::Status::NoMemory;
        }
        s.service_id = sid;
        s.registered = true;
        for (uint8_t ci = 0; ci < kMaxChars; ++ci) {
            if (chars_[ci].used && chars_[ci].service_slot == i) {
                chars_[ci].service_id = sid;
            }
        }
    }
    return netlink::Status::Ok;
}

void Bw16Ble::gap_task_entry(void* arg) noexcept
{
    static_cast<Bw16Ble*>(arg)->gap_task_run();
}

void Bw16Ble::gap_task_run() noexcept
{
    os_msg_queue_create(&g_io_q, kMaxIoMsg, sizeof(T_IO_MSG));
    os_msg_queue_create(&g_evt_q, kMaxGapMsg + kMaxIoMsg, sizeof(uint8_t));
    gap_start_bt_stack(g_evt_q, g_io_q, kMaxGapMsg);
    stack_ready_ = true;

    uint8_t event = 0;
    for (;;) {
        if (os_msg_recv(g_evt_q, &event, 0xFFFFFFFF) == true) {
            if (event == EVENT_IO_TO_APP) {
                T_IO_MSG io_msg;
                if (os_msg_recv(g_io_q, &io_msg, 0) == true) {
                    if (io_msg.type == IO_MSG_TYPE_BT_STATUS) {
                        handle_gap_io_msg(&io_msg);
                    }
                }
            } else {
                gap_handle_msg(event);
            }
        }
    }
}

netlink::Status Bw16Ble::start_stack_if_needed() noexcept
{
    if (stack_ready_) return netlink::Status::Ok;

    // Match Ameba ble_peripheral order: Wi-Fi already up, then BT stack,
    // GATT tables, gap task, then bt_coex_init — not wifi_btcoex_set_bt_on first.
    if (!(wifi_is_up(RTW_STA_INTERFACE) || wifi_is_up(RTW_AP_INTERFACE))) {
        return netlink::Status::BadState;
    }

    bt_trace_init();
    gap_config_max_le_link_num(1);
    gap_config_max_le_paired_device(1);
    bte_init();
    le_gap_init(1);

    uint8_t device_name[GAP_DEVICE_NAME_LEN] = "embed-ble";
    uint16_t appearance = GAP_GATT_APPEARANCE_UNKNOWN;
    uint8_t slave_mtu = false;
    uint8_t adv_evt = GAP_ADTYPE_ADV_IND;
    uint8_t adv_direct_type = GAP_REMOTE_ADDR_LE_PUBLIC;
    uint8_t adv_direct_addr[GAP_BD_ADDR_LEN] = {0};
    uint8_t adv_chann_map = GAP_ADVCHAN_ALL;
    uint8_t adv_filter = GAP_ADV_FILTER_ANY;
    uint16_t adv_min = kAdvIntMin;
    uint16_t adv_max = kAdvIntMax;
    uint8_t pair_mode = GAP_PAIRING_MODE_PAIRABLE;
    uint16_t auth_flags = GAP_AUTHEN_BIT_BONDING_FLAG;
    uint8_t io_cap = GAP_IO_CAP_NO_INPUT_NO_OUTPUT;

    le_set_gap_param(GAP_PARAM_DEVICE_NAME, GAP_DEVICE_NAME_LEN, device_name);
    le_set_gap_param(GAP_PARAM_APPEARANCE, sizeof appearance, &appearance);
    le_set_gap_param(GAP_PARAM_SLAVE_INIT_GATT_MTU_REQ, sizeof slave_mtu, &slave_mtu);
    le_adv_set_param(GAP_PARAM_ADV_EVENT_TYPE, sizeof adv_evt, &adv_evt);
    le_adv_set_param(GAP_PARAM_ADV_DIRECT_ADDR_TYPE, sizeof adv_direct_type, &adv_direct_type);
    le_adv_set_param(GAP_PARAM_ADV_DIRECT_ADDR, sizeof adv_direct_addr, adv_direct_addr);
    le_adv_set_param(GAP_PARAM_ADV_CHANNEL_MAP, sizeof adv_chann_map, &adv_chann_map);
    le_adv_set_param(GAP_PARAM_ADV_FILTER_POLICY, sizeof adv_filter, &adv_filter);
    le_adv_set_param(GAP_PARAM_ADV_INTERVAL_MIN, sizeof adv_min, &adv_min);
    le_adv_set_param(GAP_PARAM_ADV_INTERVAL_MAX, sizeof adv_max, &adv_max);
    gap_set_param(GAP_PARAM_BOND_PAIRING_MODE, sizeof pair_mode, &pair_mode);
    gap_set_param(GAP_PARAM_BOND_AUTHEN_REQUIREMENTS_FLAGS, sizeof auth_flags, &auth_flags);
    gap_set_param(GAP_PARAM_BOND_IO_CAPABILITIES, sizeof io_cap, &io_cap);
    le_register_app_cb(host_gap_cb);

    // GATT must be registered before gap_start_bt_stack (Ameba profile model).
    {
        const netlink::Status st = register_pending_services();
        if (st != netlink::Status::Ok) return st;
        db_frozen_ = true;
    }

    // Realtek peripheral app_task uses a large stack; BT init + GATT path
    // hard-faulted at 1024/2048 words during gap_start_bt_stack.
    if (xTaskCreate(&Bw16Ble::gap_task_entry, "bw16.ble", 4096, this,
                    tskIDLE_PRIORITY + 2, &gap_task_) != pdPASS) {
        return netlink::Status::NoMemory;
    }

    for (int i = 0; i < 100 && !stack_ready_; ++i) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (!stack_ready_) return netlink::Status::Timeout;

    bt_coex_init();

    T_GAP_DEV_STATE st{};
    for (int i = 0; i < 100; ++i) {
        le_get_gap_param(GAP_PARAM_DEV_STATE, &st);
        if (st.gap_init_state == GAP_INIT_STATE_STACK_READY) break;
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    if (st.gap_init_state != GAP_INIT_STATE_STACK_READY) {
        return netlink::Status::Timeout;
    }
    return netlink::Status::Ok;
}

netlink::Status Bw16Ble::enable() noexcept
{
    if (enabled_) return netlink::Status::Ok;
    // Defer Ameba stack bring-up until the host has pushed the GATT DB and
    // calls adv_start — matches Realtek's "profiles before gap_start" order.
    enabled_ = true;
    db_frozen_ = false;
    return netlink::Status::Ok;
}

netlink::Status Bw16Ble::disable() noexcept
{
    if (!enabled_) return netlink::Status::Ok;
    (void)adv_stop();
    (void)disconnect();
    // Ameba offers no clean bte_deinit in all builds; mark disabled and clear DB.
    enabled_ = false;
    advertising_ = false;
    db_frozen_ = false;
    (void)gatt_clear();
    return netlink::Status::Ok;
}

netlink::Status Bw16Ble::adv_start(const uint8_t* name, uint8_t name_len, uint8_t flags) noexcept
{
    // Prefer request_adv_start() from the netlink task so the pump keeps running.
    return adv_start_locked(name, name_len, flags);
}

netlink::Status Bw16Ble::adv_start_locked(const uint8_t* name, uint8_t name_len,
                                          uint8_t /*flags*/) noexcept
{
    if (!enabled_) return netlink::Status::BadState;
    if (connected_) return netlink::Status::Busy;
    if (name_len > kMaxNameLen) return netlink::Status::Invalid;

    if (!stack_ready_) {
        const netlink::Status st = start_stack_if_needed();
        if (st != netlink::Status::Ok) return st;
    } else if (!db_frozen_) {
        const netlink::Status st = register_pending_services();
        if (st != netlink::Status::Ok) return st;
        db_frozen_ = true;
    }

    uint8_t adv[31]{};
    uint8_t n = 0;
    adv[n++] = 2;
    adv[n++] = GAP_ADTYPE_FLAGS;
    adv[n++] = GAP_ADTYPE_FLAGS_GENERAL | GAP_ADTYPE_FLAGS_BREDR_NOT_SUPPORTED;
    if (name && name_len > 0) {
        const uint8_t copy = static_cast<uint8_t>((name_len > 18) ? 18 : name_len);
        adv[n++] = static_cast<uint8_t>(copy + 1);
        adv[n++] = GAP_ADTYPE_LOCAL_NAME_COMPLETE;
        memcpy(adv + n, name, copy);
        n = static_cast<uint8_t>(n + copy);
        le_set_gap_param(GAP_PARAM_DEVICE_NAME, copy, const_cast<uint8_t*>(name));
    }
    le_adv_set_param(GAP_PARAM_ADV_DATA, n, adv);

    uint8_t rsp[3] = {2, GAP_ADTYPE_APPEARANCE, 0};
    le_adv_set_param(GAP_PARAM_SCAN_RSP_DATA, sizeof rsp, rsp);

    if (le_adv_start() != GAP_CAUSE_SUCCESS) return netlink::Status::Refused;
    advertising_ = true;
    return netlink::Status::Ok;
}

netlink::Status Bw16Ble::adv_stop() noexcept
{
    if (!enabled_) return netlink::Status::BadState;
    if (!advertising_) return netlink::Status::Ok;
    (void)le_adv_stop();
    advertising_ = false;
    return netlink::Status::Ok;
}

netlink::Status Bw16Ble::notify(uint16_t handle, const uint8_t* data, uint16_t len) noexcept
{
    CharSlot* c = find_char(handle);
    if (!c || !connected_) return netlink::Status::BadState;
    if (!(c->props & netlink::kBlePropNotify)) return netlink::Status::Invalid;
    if (!(c->cccd & GATT_CLIENT_CHAR_CONFIG_NOTIFY)) return netlink::Status::BadState;
    if (len > c->max_len) return netlink::Status::Invalid;
    if (data && len > 0) {
        (void)gatt_set_value(handle, data, len);
    }
    if (!server_send_data(conn_id_, c->service_id, c->value_attrib, c->value, c->value_len,
                          GATT_PDU_TYPE_NOTIFICATION)) {
        return netlink::Status::Busy;
    }
    return netlink::Status::Ok;
}

netlink::Status Bw16Ble::disconnect() noexcept
{
    if (!enabled_ || !connected_) return netlink::Status::Ok;
    (void)le_disconnect(conn_id_);
    return netlink::Status::Ok;
}

#else // !CONFIG_BT

netlink::Status Bw16Ble::enable() noexcept
{
    return netlink::Status::Unsupported;
}
netlink::Status Bw16Ble::disable() noexcept { return netlink::Status::Ok; }
netlink::Status Bw16Ble::adv_start(const uint8_t*, uint8_t, uint8_t) noexcept
{
    return netlink::Status::Unsupported;
}
netlink::Status Bw16Ble::adv_stop() noexcept { return netlink::Status::Ok; }
netlink::Status Bw16Ble::notify(uint16_t, const uint8_t*, uint16_t) noexcept
{
    return netlink::Status::Unsupported;
}
netlink::Status Bw16Ble::disconnect() noexcept { return netlink::Status::Ok; }
netlink::Status Bw16Ble::register_pending_services() noexcept
{
    return netlink::Status::Unsupported;
}
netlink::Status Bw16Ble::start_stack_if_needed() noexcept
{
    return netlink::Status::Unsupported;
}
netlink::Status Bw16Ble::adv_start_locked(const uint8_t*, uint8_t, uint8_t) noexcept
{
    return netlink::Status::Unsupported;
}
void Bw16Ble::build_service_table(uint8_t) noexcept {}
void Bw16Ble::gap_task_entry(void*) noexcept {}
void Bw16Ble::worker_entry(void*) noexcept {}
void Bw16Ble::gap_task_run() noexcept {}
void Bw16Ble::worker_run() noexcept {}

#endif // CONFIG_BT
