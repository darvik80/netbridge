#pragma once

#include <cstdio>

#include "FreeRTOS.h"
#include "task.h"

/**
 * Console log helpers aligned with ESP-IDF letter style used on the host:
 *   I|W|E (ms) tag: message
 *
 * Prefer these over raw printf("[bw16] ...") so host/bridge greps match.
 * ANSI colors on by default (match CONFIG_LOG_COLORS=y).
 */
#ifndef BW16_LOG_USE_COLOR
#define BW16_LOG_USE_COLOR 1
#endif

#if BW16_LOG_USE_COLOR
#define BW16_LOG_C_I "\033[0;32m"
#define BW16_LOG_C_W "\033[0;33m"
#define BW16_LOG_C_E "\033[0;31m"
#define BW16_LOG_C_R "\033[0m"
#else
#define BW16_LOG_C_I ""
#define BW16_LOG_C_W ""
#define BW16_LOG_C_E ""
#define BW16_LOG_C_R ""
#endif

#define BW16_LOGI(tag, fmt, ...)                                                 \
    do {                                                                         \
        std::printf(BW16_LOG_C_I "I (%lu) %s: " fmt BW16_LOG_C_R "\n",           \
                    static_cast<unsigned long>(xTaskGetTickCount() *             \
                                               portTICK_PERIOD_MS),              \
                    (tag), ##__VA_ARGS__);                                       \
    } while (0)

#define BW16_LOGW(tag, fmt, ...)                                                 \
    do {                                                                         \
        std::printf(BW16_LOG_C_W "W (%lu) %s: " fmt BW16_LOG_C_R "\n",           \
                    static_cast<unsigned long>(xTaskGetTickCount() *             \
                                               portTICK_PERIOD_MS),              \
                    (tag), ##__VA_ARGS__);                                       \
    } while (0)

#define BW16_LOGE(tag, fmt, ...)                                                 \
    do {                                                                         \
        std::printf(BW16_LOG_C_E "E (%lu) %s: " fmt BW16_LOG_C_R "\n",           \
                    static_cast<unsigned long>(xTaskGetTickCount() *             \
                                               portTICK_PERIOD_MS),              \
                    (tag), ##__VA_ARGS__);                                       \
    } while (0)
