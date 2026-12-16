#include "net/net_link_task.h"

#include <cstring>

#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif_defaults.h"
#include "esp_timer.h"

namespace net {

namespace {

constexpr const char* kTag = "netbridge";

uint32_t ticks() noexcept
{
    return static_cast<uint32_t>(esp_timer_get_time() / 1000);
}

} // namespace

bool NetLinkTask::start(uint32_t task_priority, uint32_t stack_bytes) noexcept
{
    if (running_) return netif_ != nullptr;

    stop_req_ = false;
    tx_free_ = xQueueCreate(kTxSlots, sizeof(uint8_t));
    tx_ready_ = xQueueCreate(kTxSlots, sizeof(uint8_t));
    rx_free_ = xQueueCreate(kRxSlots, sizeof(uint8_t));
    cmd_q_ = xQueueCreate(4, sizeof(Command));
    cmd_done_ = xSemaphoreCreateBinary();
    started_ = xSemaphoreCreateBinary();
    api_mu_ = xSemaphoreCreateMutex();
    if (!tx_free_ || !tx_ready_ || !rx_free_ || !cmd_q_ || !cmd_done_ || !started_ || !api_mu_) {
        ESP_LOGE(kTag, "out of memory for the link queues");
        return false;
    }

    for (uint8_t i = 0; i < kTxSlots; ++i) xQueueSend(tx_free_, &i, 0);
    for (uint8_t i = 0; i < kRxSlots; ++i) xQueueSend(rx_free_, &i, 0);

    running_ = true;
    if (xTaskCreate(task_entry, "netlink", stack_bytes, this, task_priority, &task_) != pdPASS) {
        ESP_LOGE(kTag, "cannot start the link task");
        running_ = false;
        return false;
    }

    if (xSemaphoreTake(started_, pdMS_TO_TICKS(5000)) != pdTRUE) {
        ESP_LOGE(kTag, "link task did not come up");
        return false;
    }
    return netif_ != nullptr;
}

void NetLinkTask::stop() noexcept
{
    if (!running_) return;
    stop_req_ = true;
    const uint32_t begin = ticks();
    while (task_ != nullptr && ticks() - begin < 1000u) {
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (task_ != nullptr) {
        ESP_LOGW(kTag, "link task did not stop in time");
        return;
    }
    if (netif_) {
        esp_netif_destroy(netif_);
        netif_ = nullptr;
    }
    running_ = false;
}

void NetLinkTask::task_entry(void* arg) noexcept
{
    static_cast<NetLinkTask*>(arg)->run();
}

void NetLinkTask::run() noexcept
{
    const bool netif_ok = build_netif();
    if (!netif_ok) {
        ESP_LOGE(kTag, "no netif; the link still runs for control calls");
    }

    link_.init(&NetLinkTask::rx_sink, this);
    link_.set_wifi_cb(&NetLinkTask::wifi_cb, this);
    link_.set_ble_cb(&NetLinkTask::ble_cb, this);

    baud_ = link_.baud();
    xSemaphoreGive(started_);

    while (!stop_req_) {
        link_.poll();
        drain_tx();

        Command cmd;
        while (xQueueReceive(cmd_q_, &cmd, 0) == pdTRUE) {
            handle_command(cmd);
        }

        link_.tick(ticks());
        ready_ = link_.ready();
        peer_has_ble_ = link_.peer_has_ble();
        baud_ = link_.baud();
        credit_ = link_.tx_credit();

        // FREERTOS_HZ=100 ⇒ pdMS_TO_TICKS(2)==0 ⇒ busy-loop, IDLE1 TWDT.
        // At least one tick so IDLE runs on this core.
        TickType_t pause = pdMS_TO_TICKS(10);
        if (pause < 1) {
            pause = 1;
        }
        vTaskDelay(pause);
    }

    task_ = nullptr;
    vTaskDelete(nullptr);
}

bool NetLinkTask::build_netif() noexcept
{
    glue_.owner = this;
    glue_.base.post_attach = &NetLinkTask::post_attach_cb;
    glue_.base.netif = nullptr;

    uint8_t mac[6] = {};
    if (esp_read_mac(mac, ESP_MAC_WIFI_STA) != ESP_OK) {
        ESP_LOGW(kTag, "cannot read the factory MAC, using a derived one");
    }
    // The bridged source address must be a valid unicast: force the locally
    // administered bit like the STM32 side does.
    mac[0] |= 0x02;
    std::memcpy(glue_.mac, mac, sizeof mac);

    esp_netif_inherent_config_t inherent{};
    inherent.flags = static_cast<esp_netif_flags_t>(ESP_NETIF_DHCP_CLIENT |
                                                     ESP_NETIF_FLAG_EVENT_IP_MODIFIED |
                                                     ESP_NETIF_DEFAULT_ARP_FLAGS);
    std::memcpy(inherent.mac, mac, sizeof inherent.mac);
    inherent.get_ip_event = IP_EVENT_STA_GOT_IP;
    inherent.lost_ip_event = IP_EVENT_STA_LOST_IP;
    inherent.if_key = "NETBRIDGE_DEF";
    inherent.if_desc = "netbridge";
    inherent.route_prio = 50;

    esp_netif_config_t cfg{};
    cfg.base = &inherent;
    cfg.driver = nullptr;
    cfg.stack = ESP_NETIF_NETSTACK_DEFAULT_ETH;

    netif_ = esp_netif_new(&cfg);
    if (!netif_) {
        ESP_LOGE(kTag, "cannot create the netif");
        return false;
    }
    if (esp_netif_attach(netif_, &glue_) != ESP_OK) {
        ESP_LOGE(kTag, "cannot attach the driver to the netif");
        esp_netif_destroy(netif_);
        netif_ = nullptr;
        return false;
    }

    // Attach only wires the driver. Without start, netif_add() never runs,
    // so netif->input stays NULL and the first RX frame jumps to 0x0
    // (InstrFetchProhibited) after dhcp_start also fails on the unbound if.
    esp_netif_action_start(netif_, nullptr, 0, nullptr);

    ESP_LOGI(kTag, "netif NETBRIDGE_DEF hw %02x:%02x:%02x:%02x:%02x:%02x",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    return true;
}

esp_err_t NetLinkTask::post_attach_cb(esp_netif_t* esp_netif, void* h) noexcept
{
    auto* glue = static_cast<NetifGlue*>(h);
    if (!glue || !glue->owner) return ESP_ERR_INVALID_ARG;
    glue->base.netif = esp_netif;

    esp_netif_driver_ifconfig_t ifcfg{};
    ifcfg.handle = glue;
    ifcfg.transmit = &NetLinkTask::transmit_cb;
    ifcfg.transmit_wrap = &NetLinkTask::transmit_wrap_cb;
    ifcfg.driver_free_rx_buffer = &NetLinkTask::rx_free_cb;

    esp_err_t err = esp_netif_set_driver_config(esp_netif, &ifcfg);
    if (err != ESP_OK) return err;
    return esp_netif_set_mac(esp_netif, glue->mac);
}

bool NetLinkTask::queue_tx(const uint8_t* frame, uint32_t len) noexcept
{
    if (!frame || len == 0 || len > kFrameMax || !tx_free_ || !tx_ready_) return false;
    uint8_t idx = 0;
    if (xQueueReceive(tx_free_, &idx, 0) != pdTRUE) return false;
    if (idx >= kTxSlots) return false;

    TxSlot& slot = tx_pool_[idx];
    slot.len = static_cast<uint16_t>(len);
    std::memcpy(slot.data, frame, len);
    if (xQueueSend(tx_ready_, &idx, 0) != pdTRUE) {
        xQueueSend(tx_free_, &idx, 0);
        return false;
    }
    return true;
}

esp_err_t NetLinkTask::transmit_cb(void* h, void* buffer, size_t len) noexcept
{
    auto* glue = static_cast<NetifGlue*>(h);
    if (!glue || !glue->owner) return ESP_ERR_INVALID_ARG;
    return glue->owner->queue_tx(static_cast<const uint8_t*>(buffer),
                                 static_cast<uint32_t>(len))
               ? ESP_OK
               : ESP_ERR_NO_MEM;
}

esp_err_t NetLinkTask::transmit_wrap_cb(void* h, void* buffer, size_t len, void*) noexcept
{
    return transmit_cb(h, buffer, len);
}

void NetLinkTask::drain_tx() noexcept
{
    uint8_t idx = 0;
    while (xQueueReceive(tx_ready_, &idx, 0) == pdTRUE) {
        if (idx < kTxSlots) {
            TxSlot& slot = tx_pool_[idx];
            link_.send_data(slot.data, slot.len);
        }
        xQueueSend(tx_free_, &idx, 0);
    }
}

bool NetLinkTask::send_frame(const uint8_t* frame, uint32_t len) noexcept
{
    return queue_tx(frame, len);
}

void NetLinkTask::rx_sink(const uint8_t* frame, uint32_t len, void* ctx) noexcept
{
    static_cast<NetLinkTask*>(ctx)->on_rx(frame, len);
}

void NetLinkTask::on_rx(const uint8_t* frame, uint32_t len) noexcept
{
    if (!netif_ || !frame || len == 0 || len > kFrameMax) return;

    uint8_t idx = 0;
    if (xQueueReceive(rx_free_, &idx, 0) != pdTRUE) {
        if ((++rx_drops_ & 0x3Fu) == 1u) {
            ESP_LOGW(kTag, "RX pool exhausted, %lu frames dropped",
                     static_cast<unsigned long>(rx_drops_));
        }
        return;
    }
    if (idx >= kRxSlots) return;

    RxSlot& slot = rx_pool_[idx];
    std::memcpy(slot.data, frame, len);
    // Every failure path inside the stack releases the buffer through
    // driver_free_rx_buffer, i.e. rx_free_cb; never release it here as well.
    (void)esp_netif_receive(netif_, slot.data, len, nullptr);
}

void NetLinkTask::rx_free_cb(void* h, void* buffer) noexcept
{
    auto* glue = static_cast<NetifGlue*>(h);
    if (!glue || !glue->owner || !buffer) return;
    NetLinkTask* self = glue->owner;

    const auto base = reinterpret_cast<uintptr_t>(self->rx_pool_[0].data);
    const auto addr = reinterpret_cast<uintptr_t>(buffer);
    if (addr < base || addr >= base + sizeof(self->rx_pool_)) return;

    const auto idx = static_cast<uint8_t>((addr - base) / kFrameMax);
    xQueueSend(self->rx_free_, &idx, 0);
}

void NetLinkTask::wifi_cb(bool up, void* ctx) noexcept
{
    static_cast<NetLinkTask*>(ctx)->on_wifi(up);
}

void NetLinkTask::on_wifi(bool up) noexcept
{
    if (up) {
        const NetLink::WifiUp& w = link_.wifi_up();
        portENTER_CRITICAL(&wifi_mux_);
        wifi_up_ = w;
        portEXIT_CRITICAL(&wifi_mux_);
    }

    if (!netif_) return;
    if (up) {
        // Same as STM32/Linux hosts: adopt the bridge STA MAC so DHCP/ARP
        // replies for the associated station land on this netif.
        uint8_t mac[6]{};
        portENTER_CRITICAL(&wifi_mux_);
        std::memcpy(mac, wifi_up_.sta_mac, sizeof mac);
        portEXIT_CRITICAL(&wifi_mux_);
        bool mac_set = false;
        for (uint8_t b : mac) {
            if (b != 0) {
                mac_set = true;
                break;
            }
        }
        if (mac_set) {
            std::memcpy(glue_.mac, mac, sizeof mac);
            if (esp_netif_set_mac(netif_, mac) != ESP_OK) {
                ESP_LOGW(kTag, "cannot adopt bridge STA MAC");
            }
        }
        esp_netif_action_connected(netif_, nullptr, 0, nullptr);
    } else {
        esp_netif_action_disconnected(netif_, nullptr, 0, nullptr);
    }
}

NetLink::WifiUp NetLinkTask::wifi_up() const noexcept
{
    NetLink::WifiUp copy{};
    portENTER_CRITICAL(&wifi_mux_);
    copy = wifi_up_;
    portEXIT_CRITICAL(&wifi_mux_);
    return copy;
}

netlink::Status NetLinkTask::submit(Command& cmd) noexcept
{
    if (!running_ || !cmd_q_ || !cmd_done_ || !api_mu_) return netlink::Status::NoLink;
    if (xSemaphoreTake(api_mu_, pdMS_TO_TICKS(5000)) != pdTRUE) return netlink::Status::Busy;

    const uint16_t id = ++next_seq_;
    if (next_seq_ == 0) next_seq_ = 1;
    cmd.seq = id;
    last_status_ = netlink::Status::Timeout;

    if (xQueueSend(cmd_q_, &cmd, pdMS_TO_TICKS(5000)) != pdTRUE) {
        xSemaphoreGive(api_mu_);
        return netlink::Status::Busy;
    }

    // BleAdvStart brings up the Ameba BT stack (~10s); allow headroom.
    const uint32_t timeout_ms =
        (cmd.type == CmdType::BleAdvStart) ? 30000u : 15000u;

    netlink::Status st = netlink::Status::Timeout;
    const uint32_t begin = ticks();
    for (;;) {
        const uint32_t elapsed = ticks() - begin;
        if (elapsed >= timeout_ms) break;
        const TickType_t wait = pdMS_TO_TICKS(timeout_ms - elapsed);
        if (xSemaphoreTake(cmd_done_, wait ? wait : 1) != pdTRUE) break;
        if (done_seq_ == id) {
            st = last_status_;
            break;
        }
        // A late completion of an earlier (timed out) command; keep waiting.
    }

    xSemaphoreGive(api_mu_);
    return st;
}

void NetLinkTask::handle_command(Command& cmd) noexcept
{
    switch (cmd.type) {
    case CmdType::WifiConfig:
        last_status_ = link_.wifi_config(cmd.ssid, cmd.pass, cmd.save);
        break;
    case CmdType::WifiConnect:
        last_status_ = link_.wifi_connect();
        break;
    case CmdType::WifiDisconnect:
        last_status_ = link_.wifi_disconnect();
        break;
    case CmdType::Stats:
        last_status_ = link_.stats(last_stats_);
        break;
    case CmdType::OtaBegin:
        last_status_ = link_.ota_begin(cmd.size, cmd.sha);
        break;
    case CmdType::OtaWrite:
        last_status_ = link_.ota_write(cmd.data, cmd.len)
                           ? netlink::Status::Ok
                           : (link_.ready() ? netlink::Status::Timeout
                                            : netlink::Status::NoLink);
        break;
    case CmdType::OtaEnd:
        last_status_ = link_.ota_end();
        break;
    case CmdType::OtaAbort:
        last_status_ = link_.ota_abort();
        break;
    case CmdType::BaudUpgrade:
        last_status_ = link_.upgrade_baud() ? netlink::Status::Ok
                                            : netlink::Status::Refused;
        break;
    case CmdType::BaudDemote:
        link_.demote_baud();
        last_status_ = netlink::Status::Ok;
        break;
    case CmdType::BleEnable:
        last_status_ = link_.ble_enable();
        break;
    case CmdType::BleDisable:
        last_status_ = link_.ble_disable();
        break;
    case CmdType::BleAdvStart:
        last_status_ = link_.ble_adv_start(cmd.ssid, cmd.flags);
        break;
    case CmdType::BleAdvStop:
        last_status_ = link_.ble_adv_stop();
        break;
    case CmdType::BleGattClear:
        last_status_ = link_.ble_gatt_clear();
        break;
    case CmdType::BleGattAddService:
        last_status_ = link_.ble_gatt_add_service(cmd.uuid, cmd.uuid_len);
        break;
    case CmdType::BleGattAddChar: {
        uint16_t handle = 0;
        last_status_ = link_.ble_gatt_add_char(cmd.uuid, cmd.uuid_len, cmd.props,
                                               cmd.max_len, handle);
        if (cmd.handle_out) *cmd.handle_out = handle;
        break;
    }
    case CmdType::BleGattSetValue:
        last_status_ = link_.ble_gatt_set_value(cmd.handle, cmd.data, cmd.len);
        break;
    case CmdType::BleNotify:
        last_status_ = link_.ble_notify(cmd.handle, cmd.data, cmd.len);
        break;
    case CmdType::BleDisconnect:
        last_status_ = link_.ble_disconnect();
        break;
    case CmdType::BleStatus:
        if (cmd.ble_status_out) {
            last_status_ = link_.ble_status(*cmd.ble_status_out);
        } else {
            last_status_ = netlink::Status::Invalid;
        }
        break;
    }

    done_seq_ = cmd.seq;
    xSemaphoreGive(cmd_done_);
}

netlink::Status NetLinkTask::wifi_config(const char* ssid, const char* pass,
                                         bool save) noexcept
{
    const size_t ssid_len = ssid ? std::strlen(ssid) : 0u;
    const size_t pass_len = pass ? std::strlen(pass) : 0u;
    if (ssid_len == 0 || ssid_len > 32 || pass_len > 64) return netlink::Status::Invalid;

    Command cmd{};
    cmd.type = CmdType::WifiConfig;
    cmd.save = save;
    std::memcpy(cmd.ssid, ssid, ssid_len);
    cmd.ssid[ssid_len] = '\0';
    if (pass_len > 0) {
        std::memcpy(cmd.pass, pass, pass_len);
        cmd.pass[pass_len] = '\0';
    }
    return submit(cmd);
}

netlink::Status NetLinkTask::wifi_connect() noexcept
{
    Command cmd{};
    cmd.type = CmdType::WifiConnect;
    return submit(cmd);
}

netlink::Status NetLinkTask::wifi_disconnect() noexcept
{
    Command cmd{};
    cmd.type = CmdType::WifiDisconnect;
    return submit(cmd);
}

void NetLinkTask::set_ble_cb(NetLink::BleCb fn, void* ctx) noexcept
{
    ble_user_cb_ = fn;
    ble_user_ctx_ = ctx;
}

void NetLinkTask::ble_cb(const NetLink::BleEvt& ev, void* ctx) noexcept
{
    auto* self = static_cast<NetLinkTask*>(ctx);
    if (self && self->ble_user_cb_) self->ble_user_cb_(ev, self->ble_user_ctx_);
}

netlink::Status NetLinkTask::ble_enable() noexcept
{
    Command cmd{};
    cmd.type = CmdType::BleEnable;
    return submit(cmd);
}

netlink::Status NetLinkTask::ble_disable() noexcept
{
    Command cmd{};
    cmd.type = CmdType::BleDisable;
    return submit(cmd);
}

netlink::Status NetLinkTask::ble_adv_start(const char* name, uint8_t flags) noexcept
{
    Command cmd{};
    cmd.type = CmdType::BleAdvStart;
    cmd.flags = flags;
    if (name) {
        const size_t n = std::strlen(name);
        if (n > 20) return netlink::Status::Invalid;
        std::memcpy(cmd.ssid, name, n);
        cmd.ssid[n] = '\0';
    }
    return submit(cmd);
}

netlink::Status NetLinkTask::ble_adv_stop() noexcept
{
    Command cmd{};
    cmd.type = CmdType::BleAdvStop;
    return submit(cmd);
}

netlink::Status NetLinkTask::ble_gatt_clear() noexcept
{
    Command cmd{};
    cmd.type = CmdType::BleGattClear;
    return submit(cmd);
}

netlink::Status NetLinkTask::ble_gatt_add_service(const uint8_t* uuid, uint8_t uuid_len) noexcept
{
    if (!uuid || (uuid_len != netlink::kBleUuid16 && uuid_len != netlink::kBleUuid128)) {
        return netlink::Status::Invalid;
    }
    Command cmd{};
    cmd.type = CmdType::BleGattAddService;
    cmd.uuid_len = uuid_len;
    std::memcpy(cmd.uuid, uuid, uuid_len);
    return submit(cmd);
}

netlink::Status NetLinkTask::ble_gatt_add_char(const uint8_t* uuid, uint8_t uuid_len, uint8_t props,
                                               uint16_t max_len, uint16_t& handle_out) noexcept
{
    handle_out = 0;
    if (!uuid || (uuid_len != netlink::kBleUuid16 && uuid_len != netlink::kBleUuid128)) {
        return netlink::Status::Invalid;
    }
    Command cmd{};
    cmd.type = CmdType::BleGattAddChar;
    cmd.uuid_len = uuid_len;
    std::memcpy(cmd.uuid, uuid, uuid_len);
    cmd.props = props;
    cmd.max_len = max_len;
    cmd.handle_out = &handle_out;
    return submit(cmd);
}

netlink::Status NetLinkTask::ble_gatt_set_value(uint16_t handle, const uint8_t* data,
                                                uint16_t len) noexcept
{
    Command cmd{};
    cmd.type = CmdType::BleGattSetValue;
    cmd.handle = handle;
    cmd.data = data;
    cmd.len = len;
    return submit(cmd);
}

netlink::Status NetLinkTask::ble_notify(uint16_t handle, const uint8_t* data, uint16_t len) noexcept
{
    Command cmd{};
    cmd.type = CmdType::BleNotify;
    cmd.handle = handle;
    cmd.data = data;
    cmd.len = len;
    return submit(cmd);
}

netlink::Status NetLinkTask::ble_disconnect() noexcept
{
    Command cmd{};
    cmd.type = CmdType::BleDisconnect;
    return submit(cmd);
}

netlink::Status NetLinkTask::ble_status(netlink::BleStatusReply& out) noexcept
{
    Command cmd{};
    cmd.type = CmdType::BleStatus;
    cmd.ble_status_out = &out;
    return submit(cmd);
}

netlink::Status NetLinkTask::stats(netlink::LinkStats& out) noexcept
{
    Command cmd{};
    cmd.type = CmdType::Stats;
    const netlink::Status st = submit(cmd);
    if (st == netlink::Status::Ok) out = last_stats_;
    return st;
}

netlink::Status NetLinkTask::ota_begin(uint32_t size, const uint8_t sha256[32]) noexcept
{
    Command cmd{};
    cmd.type = CmdType::OtaBegin;
    cmd.size = size;
    std::memcpy(cmd.sha, sha256, sizeof cmd.sha);
    return submit(cmd);
}

bool NetLinkTask::ota_write(const uint8_t* data, uint16_t len) noexcept
{
    if (!data || len == 0 || len > kFrameMax) return false;
    Command cmd{};
    cmd.type = CmdType::OtaWrite;
    cmd.data = data;
    cmd.len = len;
    return submit(cmd) == netlink::Status::Ok;
}

netlink::Status NetLinkTask::ota_end() noexcept
{
    Command cmd{};
    cmd.type = CmdType::OtaEnd;
    return submit(cmd);
}

netlink::Status NetLinkTask::ota_abort() noexcept
{
    Command cmd{};
    cmd.type = CmdType::OtaAbort;
    return submit(cmd);
}

bool NetLinkTask::upgrade_baud() noexcept
{
    Command cmd{};
    cmd.type = CmdType::BaudUpgrade;
    return submit(cmd) == netlink::Status::Ok;
}

void NetLinkTask::demote_baud() noexcept
{
    Command cmd{};
    cmd.type = CmdType::BaudDemote;
    (void)submit(cmd);
}

} // namespace net
