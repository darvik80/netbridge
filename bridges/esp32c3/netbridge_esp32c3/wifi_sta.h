#ifndef WIFI_STA_H
#define WIFI_STA_H

#include <cstdint>

#include "netlink/net_link_proto.h"

/**
 * @brief ESP32-C3 Wi-Fi station with credentials in NVS.
 *
 * The station association is all this class provides; IPv4, DHCP and the
 * application protocol live on the STM32. The event handlers only maintain a
 * snapshot, so the protocol task polls it without cross-task callbacks.
 */
class WifiSta {
public:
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

    /** @brief Called after STA_CONNECTED once esp_netif has reclaimed RX. */
    using RxHook = void (*)(void* ctx);

    /** @brief Bring up the station and reconnect with stored credentials. */
    bool start() noexcept;

    /**
     * @brief Register a hook that reclaims the Wi-Fi RX path for L2 bridging.
     * Must run after esp_netif's connect handler (this class registers later).
     */
    void set_rx_hook(RxHook hook, void* ctx) noexcept;

    /** @brief Apply credentials and connect; @p save persists them in NVS. */
    bool configure(const char* ssid, const char* pass, bool save) noexcept;

    /** @brief Reconnect using the active configuration. */
    bool connect() noexcept;

    /** @brief Drop the association. */
    void disconnect() noexcept;

    /** @brief Consistent copy of the association state. */
    Snapshot snapshot() const noexcept;

    /** @brief true when NVS held a non-empty SSID at start or configure. */
    bool configured() const noexcept;

    /**
     * @brief Dotted-quad IPv4 addresses of the STA netif (diagnostics only).
     * @param[out] ip,gw,mask  16-byte NUL-terminated buffers.
     */
    void ifinfo(uint8_t ip[16], uint8_t gw[16], uint8_t mask[16]) const noexcept;
};

#endif // WIFI_STA_H
