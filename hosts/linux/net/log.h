#ifndef NETBRIDGE_LINUX_LOG_H
#define NETBRIDGE_LINUX_LOG_H

/**
 * @file log.h
 * @brief Console/syslog logging for the Linux host daemon.
 *
 * The daemon runs unattended from an init script, so messages go to syslog
 * unless stderr was requested explicitly (--verbose) or is a terminal.
 */

namespace netbridge::log {

enum class Level {
    Debug,
    Info,
    Warn,
    Error,
};

/** @brief Select the sink; debug messages follow @p verbose in either case. */
void open(bool use_stderr, bool verbose) noexcept;

/** @brief Is the debug level enabled? */
bool debug_enabled() noexcept;

void write(Level level, const char* fmt, ...) __attribute__((format(printf, 2, 3)));

} // namespace netbridge::log

#define NB_LOGD(...) \
    do { if (::netbridge::log::debug_enabled()) \
             ::netbridge::log::write(::netbridge::log::Level::Debug, __VA_ARGS__); } while (0)
#define NB_LOGI(...) ::netbridge::log::write(::netbridge::log::Level::Info, __VA_ARGS__)
#define NB_LOGW(...) ::netbridge::log::write(::netbridge::log::Level::Warn, __VA_ARGS__)
#define NB_LOGE(...) ::netbridge::log::write(::netbridge::log::Level::Error, __VA_ARGS__)

#endif
