/* 与生产 rtt_log.h 使用同一保护宏，防止 debug_log.h 与 app.c 分别解析到两份定义。 */
#ifndef RTT_LOG_H
#define RTT_LOG_H

/* 与生产 rtt_log.h 保持同名保护，测试桩直接提供同名函数与宏。 */

#include <stddef.h>
#include <stdint.h>

void rtt_log_init(void);
void test_log(const char* format, ...);
void rtt_write(const char* str);
void rtt_printf(const char* fmt, ...);
void rtt_raw_hex(const char* source, const uint8_t* data, size_t len);
void rtt_raw_line(const char* source, const char* line, size_t len);

#ifndef ENABLE_DEBUG_LOG
#define ENABLE_DEBUG_LOG 0 /* 测试默认静默；需要观察日志时 -DENABLE_DEBUG_LOG=1 */
#endif

/* 输出类别位掩码：与生产头保持一致，测试可自行定义覆盖 */
#ifndef LOG_MOD_APP
#define LOG_MOD_APP    (1u << 0)
#define LOG_MOD_MEAS   (1u << 1)
#define LOG_MOD_RANGER (1u << 2)
#define LOG_MOD_ATT    (1u << 3)
#define LOG_MOD_GNSS   (1u << 4)
#define LOG_MOD_PWR    (1u << 5)
#define LOG_MOD_THERM  (1u << 6)
#define LOG_MOD_STORE  (1u << 7)
#define LOG_MOD_CALIB  (1u << 8)
#define LOG_MOD_BSP    (1u << 9)
#define LOG_MOD_CMPS_RAW      (1u << 10)
#define LOG_MOD_CMPS_PARSED   (1u << 11)
#define LOG_MOD_RANGER_RAW    (1u << 12)
#define LOG_MOD_RANGER_PARSED (1u << 13)
#define LOG_MOD_GNSS_RAW      (1u << 14)
#define LOG_MOD_GNSS_PARSED   (1u << 15)
#define LOG_MOD_ALL    0xFFFFu
#endif

#ifndef LOG_MOD_ENABLED
#define LOG_MOD_ENABLED LOG_MOD_ALL
#endif

#ifndef LOG_TAG
#define LOG_TAG "TEST"
#endif

#if ENABLE_DEBUG_LOG
/* 测试桩：所有日志统一走 test_log，带与固件一致的 [TAG][级别] 前缀 */
#define LOGD(...) test_log("[" LOG_TAG "][D] " __VA_ARGS__)
#define LOGI(...) test_log("[" LOG_TAG "][I] " __VA_ARGS__)
#define LOGW(...) test_log("[" LOG_TAG "][W] " __VA_ARGS__)
#define LOGE(...) test_log("[" LOG_TAG "][E] " __VA_ARGS__)

#define LOG_DEV_HEX(bit, tag, data, len)                                      \
    do                                                                        \
    {                                                                         \
        if ((bit) != 0u)                                                      \
        {                                                                     \
            test_log("[%s][D] %s len=%u", LOG_TAG, (tag), (unsigned)(len));    \
        }                                                                     \
    } while (0)
#define LOG_DEV_OUT(bit, lvl_chr, lvl_num, ...)                               \
    do                                                                        \
    {                                                                         \
        if ((bit) != 0u)                                                      \
        {                                                                     \
            test_log("[" LOG_TAG "][" lvl_chr "] " __VA_ARGS__);              \
        }                                                                     \
    } while (0)
#else
#define LOGD(...) ((void)0)
#define LOGI(...) ((void)0)
#define LOGW(...) ((void)0)
#define LOGE(...) ((void)0)
#define LOG_DEV_HEX(bit, tag, data, len)                                      \
    do                                                                        \
    {                                                                         \
        (void)(bit);                                                          \
        if (0)                                                                \
        {                                                                     \
            test_log("%s len=%u", (tag), (unsigned)(len));                    \
        }                                                                     \
    } while (0)
#define LOG_DEV_OUT(bit, lvl_chr, lvl_num, ...)                               \
    do                                                                        \
    {                                                                         \
        (void)(bit);                                                          \
        if (0)                                                                \
        {                                                                     \
            test_log(__VA_ARGS__);                                            \
        }                                                                     \
    } while (0)
#endif

#define CMPS_RAW_HEX(tag, data, len)  LOG_DEV_HEX(LOG_MOD_CMPS_RAW, tag, data, len)
#define CMPS_PARSED(...)              LOG_DEV_OUT(LOG_MOD_CMPS_PARSED, "I", 1, __VA_ARGS__)
#define RANG_RAW_HEX(tag, data, len)  LOG_DEV_HEX(LOG_MOD_RANGER_RAW, tag, data, len)
#define RANG_PARSED(...)              LOG_DEV_OUT(LOG_MOD_RANGER_PARSED, "I", 1, __VA_ARGS__)
#define GNSS_RAW_LINE(...)            LOG_DEV_OUT(LOG_MOD_GNSS_RAW, "D", 0, __VA_ARGS__)
#define GNSS_PARSED(...)              LOG_DEV_OUT(LOG_MOD_GNSS_PARSED, "I", 1, __VA_ARGS__)

#endif
