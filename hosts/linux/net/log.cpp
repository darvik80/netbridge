#include "net/log.h"

#include <cstdarg>
#include <cstdio>
#include <syslog.h>
#include <unistd.h>

namespace netbridge::log {
namespace {

bool g_stderr = false;
bool g_verbose = false;
bool g_syslog = false;

int priority(Level level) noexcept
{
    switch (level) {
    case Level::Debug: return LOG_DEBUG;
    case Level::Info:  return LOG_INFO;
    case Level::Warn:  return LOG_WARNING;
    case Level::Error: return LOG_ERR;
    }
    return LOG_INFO;
}

} // namespace

void open(bool use_stderr, bool verbose) noexcept
{
    g_stderr  = use_stderr || isatty(STDERR_FILENO) != 0;
    g_verbose = verbose;
    if (!g_stderr) {
        openlog("netbridge", LOG_PID, LOG_DAEMON);
        g_syslog = true;
    }
}

bool debug_enabled() noexcept { return g_verbose; }

void write(Level level, const char* fmt, ...)
{
    char text[512];
    va_list ap;
    va_start(ap, fmt);
    const int n = std::vsnprintf(text, sizeof text, fmt, ap);
    va_end(ap);
    if (n <= 0) return;

    if (g_syslog) {
        syslog(priority(level), "%s", text);
    } else {
        static const char* const kTag[] = {"debug", "info", "warn", "error"};
        std::fprintf(stderr, "netbridge[%s]: %s\n", kTag[static_cast<int>(level)], text);
        std::fflush(stderr);
    }
}

} // namespace netbridge::log
