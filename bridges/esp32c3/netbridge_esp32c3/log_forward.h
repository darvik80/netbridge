#ifndef LOG_FORWARD_H
#define LOG_FORWARD_H

class Bridge;

/** @brief Route ESP_LOG output into netlink Log frames (UART0 output stays). */
void log_forward_start(Bridge* bridge) noexcept;

/** @brief Send queued lines; call from the bridge task. */
void log_forward_pump() noexcept;

#endif // LOG_FORWARD_H
