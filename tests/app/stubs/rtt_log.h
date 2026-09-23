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

#ifndef LOG_TAG
#define LOG_TAG "TEST"
#endif

#if ENABLE_DEBUG_LOG
/* 测试桩：所有日志统一走 test_log，带与固件一致的 [TAG][级别] 前缀 */
#define LOGD(...) test_log("[" LOG_TAG "][D] " __VA_ARGS__)
#define LOGI(...) test_log("[" LOG_TAG "][I] " __VA_ARGS__)
#define LOGW(...) test_log("[" LOG_TAG "][W] " __VA_ARGS__)
#define LOGE(...) test_log("[" LOG_TAG "][E] " __VA_ARGS__)
#else
#define LOGD(...) ((void)0)
#define LOGI(...) ((void)0)
#define LOGW(...) ((void)0)
#define LOGE(...) ((void)0)
#endif

#endif
