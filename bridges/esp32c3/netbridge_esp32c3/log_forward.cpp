#include "log_forward.h"

#include <cstdarg>
#include <cstdio>
#include <cstring>

#include "bridge.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

namespace {

constexpr int kSlots    = 24;   ///< Was 8: EVT_UP/NimBLE spam dropped peer log lines.
constexpr size_t kTextMax = 120;

struct Line {
    uint8_t len;
    char    text[kTextMax];
};

Bridge* g_bridge = nullptr;
vprintf_like_t g_original = nullptr;

StaticQueue_t g_queue_ctl;
alignas(Line) uint8_t g_queue_store[kSlots * sizeof(Line)] = {};
QueueHandle_t g_queue = nullptr;

int forward_hook(const char* fmt, va_list args)
{
    va_list copy;
    va_copy(copy, args);

    char text[160];
    const int n = std::vsnprintf(text, sizeof text, fmt, args);
    if (n > 0 && g_queue) {
        Line line{};
        size_t len = static_cast<size_t>(n) < sizeof text ? static_cast<size_t>(n) : sizeof text - 1;
        while (len > 0 && (text[len - 1] == '\n' || text[len - 1] == '\r')) --len;
        if (len > kTextMax) len = kTextMax;
        line.len = static_cast<uint8_t>(len);
        std::memcpy(line.text, text, len);
        (void)xQueueSend(g_queue, &line, 0);
    }

    const int out = g_original ? g_original(fmt, copy) : n;
    va_end(copy);
    return out;
}

} // namespace

void log_forward_start(Bridge* bridge) noexcept
{
    g_bridge = bridge;
    g_queue = xQueueCreateStatic(kSlots, sizeof(Line), g_queue_store, &g_queue_ctl);
    g_original = esp_log_set_vprintf(&forward_hook);
}

void log_forward_pump() noexcept
{
    if (!g_queue || !g_bridge) return;
    Line line;
    while (xQueueReceive(g_queue, &line, 0) == pdTRUE) {
        g_bridge->log_line(line.text, line.len);
    }
}
