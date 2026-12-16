#include "bridge_ble.h"

#include <cstring>

#include "esp_log.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

extern "C" void ble_store_config_init(void);

namespace {

constexpr const char* kTag = "bridge.ble";

struct GattTables {
    ble_uuid_any_t svc_uuid[BridgeBle::kMaxServices]{};
    ble_uuid_any_t chr_uuid[BridgeBle::kMaxChars]{};
    ble_gatt_chr_def chrs[BridgeBle::kMaxServices][BridgeBle::kMaxChars + 1]{};
    ble_gatt_svc_def svcs[BridgeBle::kMaxServices + 1]{};
};

GattTables& tables()
{
    static GattTables t;
    return t;
}

void fill_uuid(ble_uuid_any_t& out, const uint8_t* uuid, uint8_t uuid_len)
{
    std::memset(&out, 0, sizeof out);
    if (uuid_len == netlink::kBleUuid16) {
        out.u.type = BLE_UUID_TYPE_16;
        out.u16.value = static_cast<uint16_t>(uuid[0] | (static_cast<uint16_t>(uuid[1]) << 8));
    } else {
        out.u.type = BLE_UUID_TYPE_128;
        std::memcpy(out.u128.value, uuid, 16);
    }
}

uint16_t props_to_flags(uint8_t props)
{
    uint16_t f = 0;
    if (props & netlink::kBlePropRead) f |= BLE_GATT_CHR_F_READ;
    if (props & netlink::kBlePropWrite) f |= BLE_GATT_CHR_F_WRITE;
    if (props & netlink::kBlePropWriteNr) f |= BLE_GATT_CHR_F_WRITE_NO_RSP;
    if (props & netlink::kBlePropNotify) f |= BLE_GATT_CHR_F_NOTIFY;
    if (props & netlink::kBlePropIndicate) f |= BLE_GATT_CHR_F_INDICATE;
    return f;
}

} // namespace

BridgeBle* BridgeBle::self_ = nullptr;

bool BridgeBle::init() noexcept
{
    if (self_ && self_ != this) return false;
    self_ = this;
    lock_ = xSemaphoreCreateMutex();
    evt_q_ = xQueueCreate(kEvtSlots, sizeof(EvtMsg));
    job_q_ = xQueueCreate(2, sizeof(AdvJob));
    adv_done_q_ = xQueueCreate(2, sizeof(netlink::Status));
    synced_ = xSemaphoreCreateBinary();
    if (!lock_ || !evt_q_ || !job_q_ || !adv_done_q_ || !synced_) return false;
    if (xTaskCreate(&BridgeBle::worker_entry, "c3.ble.w", 4096, this, 5, &worker_task_) !=
        pdPASS) {
        return false;
    }
    return true;
}

void BridgeBle::worker_entry(void* arg) noexcept
{
    static_cast<BridgeBle*>(arg)->worker_run();
}

void BridgeBle::worker_run() noexcept
{
    AdvJob job{};
    for (;;) {
        if (xQueueReceive(job_q_, &job, portMAX_DELAY) != pdTRUE) continue;
        const netlink::Status st = adv_start_locked(job.name, job.name_len, job.flags);
        (void)xQueueSend(adv_done_q_, &st, 0);
        wake();
    }
}

bool BridgeBle::request_adv_start(const uint8_t* name, uint8_t name_len, uint8_t flags) noexcept
{
    if (!job_q_) return false;
    if (name_len > kMaxNameLen) return false;
    AdvJob job{};
    job.name_len = name_len;
    job.flags = flags;
    if (name && name_len > 0) std::memcpy(job.name, name, name_len);
    job.name[name_len] = '\0';
    return xQueueSend(job_q_, &job, 0) == pdTRUE;
}

bool BridgeBle::take_adv_result(netlink::Status& out) noexcept
{
    if (!adv_done_q_) return false;
    return xQueueReceive(adv_done_q_, &out, 0) == pdTRUE;
}

void BridgeBle::wake() noexcept
{
    if (wake_fn_) wake_fn_(wake_ctx_);
}

bool BridgeBle::push_evt(const EvtMsg& msg) noexcept
{
    if (!evt_q_) return false;
    if (xQueueSend(evt_q_, &msg, 0) != pdTRUE) return false;
    wake();
    return true;
}

bool BridgeBle::take_evt(EvtMsg& out) noexcept
{
    if (!evt_q_) return false;
    return xQueueReceive(evt_q_, &out, 0) == pdTRUE;
}

BridgeBle::CharSlot* BridgeBle::find_char(uint16_t handle) noexcept
{
    if (handle == 0 || handle > kMaxChars) return nullptr;
    CharSlot& c = chars_[handle - 1];
    return c.used ? &c : nullptr;
}

BridgeBle::CharSlot* BridgeBle::find_char_by_val_handle(uint16_t val_handle) noexcept
{
    for (uint8_t i = 0; i < kMaxChars; ++i) {
        if (chars_[i].used && chars_[i].val_handle == val_handle) return &chars_[i];
    }
    return nullptr;
}

void BridgeBle::status(netlink::BleStatusReply& out) const noexcept
{
    out = {};
    out.enabled = enabled_ ? 1 : 0;
    out.advertising = advertising_ ? 1 : 0;
    out.connected = connected_ ? 1 : 0;
    out.addr_type = peer_addr_type_;
    std::memcpy(out.peer_addr, peer_addr_, 6);
    out.char_count = char_count_;
}

netlink::Status BridgeBle::gatt_clear() noexcept
{
    if (db_frozen_ || advertising_ || connected_) return netlink::Status::BadState;
    service_count_ = 0;
    char_count_ = 0;
    open_service_ = -1;
    for (auto& s : services_) s = {};
    for (auto& c : chars_) c = {};
    return netlink::Status::Ok;
}

netlink::Status BridgeBle::gatt_add_service(const uint8_t* uuid, uint8_t uuid_len) noexcept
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
    std::memcpy(s.uuid, uuid, uuid_len);
    open_service_ = static_cast<int8_t>(service_count_);
    ++service_count_;
    return netlink::Status::Ok;
}

netlink::Status BridgeBle::gatt_add_char(const uint8_t* uuid, uint8_t uuid_len, uint8_t props,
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
    std::memcpy(c.uuid, uuid, uuid_len);
    handle_out = static_cast<uint16_t>(char_count_ + 1);
    ++char_count_;
    return netlink::Status::Ok;
}

netlink::Status BridgeBle::gatt_set_value(uint16_t handle, const uint8_t* data,
                                          uint16_t len) noexcept
{
    CharSlot* c = find_char(handle);
    if (!c) return netlink::Status::Invalid;
    if (!data && len > 0) return netlink::Status::Invalid;
    if (len > c->max_len) return netlink::Status::Invalid;
    if (lock_) xSemaphoreTake(lock_, portMAX_DELAY);
    if (len > 0) std::memcpy(c->value, data, len);
    c->value_len = len;
    if (lock_) xSemaphoreGive(lock_);
    return netlink::Status::Ok;
}

void BridgeBle::host_task(void* /*param*/)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void BridgeBle::on_reset(int reason)
{
    ESP_LOGW(kTag, "nimble reset reason=%d", reason);
}

void BridgeBle::on_sync()
{
    BridgeBle* self = instance();
    if (!self) return;
    int rc = ble_hs_id_infer_auto(0, &self->own_addr_type_);
    if (rc != 0) {
        ESP_LOGE(kTag, "addr infer rc=%d", rc);
        return;
    }
    self->stack_ready_ = true;
    if (self->synced_) xSemaphoreGive(self->synced_);
    if (self->want_adv_) {
        (void)self->start_advertising();
    }
}

int BridgeBle::gap_event(struct ble_gap_event* event, void* arg)
{
    auto* self = static_cast<BridgeBle*>(arg);
    if (!self) return 0;

    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            self->conn_handle_ = event->connect.conn_handle;
            self->connected_ = true;
            self->advertising_ = false;
            struct ble_gap_conn_desc desc{};
            if (ble_gap_conn_find(event->connect.conn_handle, &desc) == 0) {
                self->peer_addr_type_ = desc.peer_id_addr.type;
                std::memcpy(self->peer_addr_, desc.peer_id_addr.val, 6);
                EvtMsg msg{};
                msg.type = HostEvt::Connected;
                msg.addr_type = desc.peer_id_addr.type;
                std::memcpy(msg.addr, desc.peer_id_addr.val, 6);
                self->push_evt(msg);
            }
        } else if (self->want_adv_) {
            (void)self->start_advertising();
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT: {
        EvtMsg msg{};
        msg.type = HostEvt::Disconnected;
        msg.data[0] = static_cast<uint8_t>(event->disconnect.reason & 0xFF);
        msg.data_len = 1;
        self->push_evt(msg);
        self->connected_ = false;
        self->conn_handle_ = 0xFFFF;
        std::memset(self->peer_addr_, 0, 6);
        self->peer_addr_type_ = 0;
        for (uint8_t i = 0; i < kMaxChars; ++i) self->chars_[i].cccd = 0;
        if (self->want_adv_) (void)self->start_advertising();
        return 0;
    }

    case BLE_GAP_EVENT_ADV_COMPLETE:
        self->advertising_ = false;
        if (self->want_adv_ && !self->connected_) (void)self->start_advertising();
        return 0;

    case BLE_GAP_EVENT_SUBSCRIBE: {
        CharSlot* c = self->find_char_by_val_handle(event->subscribe.attr_handle);
        if (!c) return 0;
        const uint16_t bits = event->subscribe.cur_notify
                                  ? 0x0001
                                  : (event->subscribe.cur_indicate ? 0x0002 : 0);
        c->cccd = bits;
        EvtMsg msg{};
        msg.type = HostEvt::Cccd;
        msg.handle = static_cast<uint16_t>((c - self->chars_) + 1);
        msg.cccd = bits;
        self->push_evt(msg);
        return 0;
    }

    default:
        return 0;
    }
}

int BridgeBle::gatt_access(uint16_t /*conn*/, uint16_t attr, struct ble_gatt_access_ctxt* ctxt,
                           void* arg)
{
    auto* self = static_cast<BridgeBle*>(arg);
    if (!self) return BLE_ATT_ERR_UNLIKELY;
    CharSlot* c = self->find_char_by_val_handle(attr);
    if (!c) return BLE_ATT_ERR_UNLIKELY;

    switch (ctxt->op) {
    case BLE_GATT_ACCESS_OP_READ_CHR: {
        if (self->lock_) xSemaphoreTake(self->lock_, portMAX_DELAY);
        const uint16_t n = c->value_len;
        const int rc = os_mbuf_append(ctxt->om, c->value, n);
        if (self->lock_) xSemaphoreGive(self->lock_);
        return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    case BLE_GATT_ACCESS_OP_WRITE_CHR: {
        uint16_t om_len = OS_MBUF_PKTLEN(ctxt->om);
        uint8_t buf[kMaxValue];
        if (om_len > c->max_len) om_len = c->max_len;
        if (om_len > sizeof buf) om_len = sizeof buf;
        if (ble_hs_mbuf_to_flat(ctxt->om, buf, om_len, &om_len) != 0) {
            return BLE_ATT_ERR_UNLIKELY;
        }
        if (self->lock_) xSemaphoreTake(self->lock_, portMAX_DELAY);
        if (om_len > 0) std::memcpy(c->value, buf, om_len);
        c->value_len = om_len;
        if (self->lock_) xSemaphoreGive(self->lock_);

        EvtMsg msg{};
        msg.type = HostEvt::Write;
        msg.handle = static_cast<uint16_t>((c - self->chars_) + 1);
        msg.data_len = om_len;
        if (om_len > 0) std::memcpy(msg.data, buf, om_len);
        self->push_evt(msg);
        return 0;
    }
    default:
        return BLE_ATT_ERR_UNLIKELY;
    }
}

netlink::Status BridgeBle::register_gatt() noexcept
{
    if (gatt_registered_) return netlink::Status::Ok;

    GattTables& t = tables();
    t = {};

    if (service_count_ == 0) {
        // Stack bring-up without advertising: empty GATT DB is fine.
        t.svcs[0] = {};
        int rc = ble_gatts_count_cfg(t.svcs);
        if (rc != 0) return netlink::Status::NoMemory;
        rc = ble_gatts_add_svcs(t.svcs);
        if (rc != 0) return netlink::Status::NoMemory;
        gatt_registered_ = true;
        db_frozen_ = true;
        return netlink::Status::Ok;
    }

    for (uint8_t si = 0; si < service_count_; ++si) {
        fill_uuid(t.svc_uuid[si], services_[si].uuid, services_[si].uuid_len);
        uint8_t ci_out = 0;
        for (uint8_t ci = 0; ci < char_count_; ++ci) {
            CharSlot& c = chars_[ci];
            if (!c.used || c.service_slot != si) continue;
            fill_uuid(t.chr_uuid[ci], c.uuid, c.uuid_len);
            t.chrs[si][ci_out].uuid = &t.chr_uuid[ci].u;
            t.chrs[si][ci_out].access_cb = gatt_access;
            t.chrs[si][ci_out].arg = this;
            t.chrs[si][ci_out].flags = props_to_flags(c.props);
            t.chrs[si][ci_out].val_handle = &c.val_handle;
            ++ci_out;
        }
        t.chrs[si][ci_out] = {};
        t.svcs[si].type = BLE_GATT_SVC_TYPE_PRIMARY;
        t.svcs[si].uuid = &t.svc_uuid[si].u;
        t.svcs[si].characteristics = t.chrs[si];
    }
    t.svcs[service_count_] = {};

    int rc = ble_gatts_count_cfg(t.svcs);
    if (rc != 0) {
        ESP_LOGE(kTag, "gatts_count_cfg rc=%d", rc);
        return netlink::Status::NoMemory;
    }
    rc = ble_gatts_add_svcs(t.svcs);
    if (rc != 0) {
        ESP_LOGE(kTag, "gatts_add_svcs rc=%d", rc);
        return netlink::Status::NoMemory;
    }
    gatt_registered_ = true;
    db_frozen_ = true;
    return netlink::Status::Ok;
}

netlink::Status BridgeBle::start_stack_if_needed() noexcept
{
    if (stack_ready_) return netlink::Status::Ok;

    esp_err_t err = nimble_port_init();
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "nimble_port_init: %s", esp_err_to_name(err));
        return netlink::Status::Refused;
    }

    ble_hs_cfg.reset_cb = on_reset;
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;

    // Just Works bonding for peers that require encryption.
    ble_hs_cfg.sm_io_cap = BLE_HS_IO_NO_INPUT_OUTPUT;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 0;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;

    ble_svc_gap_init();
    ble_svc_gatt_init();

    const netlink::Status gst = register_gatt();
    if (gst != netlink::Status::Ok) {
        nimble_port_deinit();
        return gst;
    }

    ble_store_config_init();
    if (synced_) {
        while (xSemaphoreTake(synced_, 0) == pdTRUE) {
        }
    }
    nimble_port_freertos_init(host_task);

    if (!synced_ || xSemaphoreTake(synced_, pdMS_TO_TICKS(5000)) != pdTRUE) {
        ESP_LOGE(kTag, "nimble sync timeout");
        return netlink::Status::Timeout;
    }
    return netlink::Status::Ok;
}

netlink::Status BridgeBle::start_advertising() noexcept
{
    if (adv_name_[0] != '\0') {
        (void)ble_svc_gap_device_name_set(adv_name_);
    }

    struct ble_hs_adv_fields fields{};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    if (adv_name_[0] != '\0') {
        fields.name = reinterpret_cast<const uint8_t*>(adv_name_);
        fields.name_len = static_cast<uint8_t>(std::strlen(adv_name_));
        fields.name_is_complete = 1;
    }
    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGW(kTag, "adv fields rc=%d", rc);
        return netlink::Status::Refused;
    }

    struct ble_gap_adv_params adv{};
    adv.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv.disc_mode = BLE_GAP_DISC_MODE_GEN;
    rc = ble_gap_adv_start(own_addr_type_, nullptr, BLE_HS_FOREVER, &adv, gap_event, this);
    if (rc != 0 && rc != BLE_HS_EALREADY) {
        ESP_LOGW(kTag, "adv start rc=%d", rc);
        return netlink::Status::Refused;
    }
    advertising_ = true;
    ESP_LOGI(kTag, "advertising as %s", adv_name_[0] ? adv_name_ : "(no-name)");
    return netlink::Status::Ok;
}

netlink::Status BridgeBle::ensure_stack() noexcept
{
    enabled_ = true;
    return start_stack_if_needed();
}

netlink::Status BridgeBle::enable() noexcept
{
    if (enabled_) return netlink::Status::Ok;
    enabled_ = true;
    db_frozen_ = false;
    return netlink::Status::Ok;
}

netlink::Status BridgeBle::disable() noexcept
{
    if (!enabled_) return netlink::Status::Ok;
    want_adv_ = false;
    (void)adv_stop();
    (void)disconnect();
    enabled_ = false;
    advertising_ = false;
    db_frozen_ = false;
    // Keep NimBLE host up after first bring-up; clear pending DB only.
    if (!gatt_registered_) {
        (void)gatt_clear();
    }
    return netlink::Status::Ok;
}

netlink::Status BridgeBle::adv_start(const uint8_t* name, uint8_t name_len, uint8_t flags) noexcept
{
    return adv_start_locked(name, name_len, flags);
}

netlink::Status BridgeBle::adv_start_locked(const uint8_t* name, uint8_t name_len,
                                            uint8_t /*flags*/) noexcept
{
    if (!enabled_) return netlink::Status::BadState;
    if (connected_) return netlink::Status::Busy;
    if (name_len > kMaxNameLen) return netlink::Status::Invalid;

    if (name && name_len > 0) {
        std::memcpy(adv_name_, name, name_len);
        adv_name_[name_len] = '\0';
    } else {
        std::strncpy(adv_name_, "embed-ble", sizeof adv_name_ - 1);
    }

    want_adv_ = true;

    if (!stack_ready_) {
        const netlink::Status st = start_stack_if_needed();
        if (st != netlink::Status::Ok) {
            want_adv_ = false;
            return st;
        }
        // sync_cb may already have started advertising when want_adv_ was set.
        if (advertising_) return netlink::Status::Ok;
    } else if (!gatt_registered_) {
        const netlink::Status st = register_gatt();
        if (st != netlink::Status::Ok) {
            want_adv_ = false;
            return st;
        }
    }

    return start_advertising();
}

netlink::Status BridgeBle::adv_stop() noexcept
{
    want_adv_ = false;
    if (!enabled_) return netlink::Status::BadState;
    if (!advertising_) return netlink::Status::Ok;
    if (ble_gap_adv_active()) (void)ble_gap_adv_stop();
    advertising_ = false;
    return netlink::Status::Ok;
}

netlink::Status BridgeBle::notify(uint16_t handle, const uint8_t* data, uint16_t len) noexcept
{
    CharSlot* c = find_char(handle);
    if (!c || !connected_) return netlink::Status::BadState;
    if (!(c->props & netlink::kBlePropNotify)) return netlink::Status::Invalid;
    if (!(c->cccd & 0x0001)) return netlink::Status::BadState;
    if (len > c->max_len) return netlink::Status::Invalid;
    if (data && len > 0) (void)gatt_set_value(handle, data, len);
    if (c->val_handle == 0) return netlink::Status::BadState;

    struct os_mbuf* om = ble_hs_mbuf_from_flat(c->value, c->value_len);
    if (!om) return netlink::Status::NoMemory;
    const int rc = ble_gatts_notify_custom(conn_handle_, c->val_handle, om);
    return rc == 0 ? netlink::Status::Ok : netlink::Status::Busy;
}

netlink::Status BridgeBle::disconnect() noexcept
{
    if (!enabled_ || !connected_) return netlink::Status::Ok;
    (void)ble_gap_terminate(conn_handle_, BLE_ERR_REM_USER_CONN_TERM);
    return netlink::Status::Ok;
}
