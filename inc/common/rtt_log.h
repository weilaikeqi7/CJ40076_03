/**
 * @file rtt_log.h
 * @brief 最小 SEGGER RTT 上行通道（通道 0）+ 模块化调试日志
 *
 * 控制块与 J-Link RTT Viewer / J-Link RTT Client 兼容。
 * 日志统一走 rtt_printf。
 *
 * ============================== 日志开关 ==============================
 * 总开关 ENABLE_DEBUG_LOG 由编译配置自动判定（无需手工修改代码）：
 *   1. CMake 构建时通过生成器表达式注入：Debug 配置 -> 1，Release 配置 -> 0；
 *   2. 脱离 CMake 编译（未显式 -DENABLE_DEBUG_LOG=...）时按 NDEBUG 兜底推断：
 *      定义了 NDEBUG（Release 惯例）视为 0，否则视为 1。
 * 总开关关闭时所有日志宏展开为 ((void)0)，不占用任何 Flash/RAM/运行时间。
 *
 * ============================== 模块化 ==============================
 * 每个模块对应一个位掩码（LOG_MOD_xxx），编译期通过 LOG_MOD_ENABLED
 * 过滤：默认全开，想只看某几个模块时改掩码即可（如只看测距与罗盘：
 * #define LOG_MOD_ENABLED (LOG_MOD_MEAS | LOG_MOD_RANGER | LOG_MOD_ATT)）。
 * 级别过滤 LOG_LEVEL：屏蔽低于该级别的输出（DEBUG < INFO < WARN < ERROR）。
 *
 * 各 .c 文件在包含本头文件 **之前** 定义本文件的标签与模块位：
 *   #define LOG_TAG   "MEAS"
 *   #define LOG_MOD_ID LOG_MOD_MEAS
 *   #include "rtt_log.h"
 * 未定义时退化为 APP 模块。输出格式：[TAG][级别] 消息\r\n
 *
 * 说明（浮点支持）：
 * 1. 工程默认使用 newlib-nano（--specs=nano.specs），若要在日志中使用 %f，
 *    需在 CMake 链接选项中添加 `-Wl,-u,_printf_float`（或 `-u _printf_float`）。
 * 2. 未开启 _printf_float 时，请先将浮点数转换为整数（如乘以 1000）分步打印。
 */
#ifndef RTT_LOG_H
#define RTT_LOG_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 保留初始化入口；控制块和上行缓冲在静态初始化时就绪。 */
void rtt_log_init(void);
/** str 须为非空、以 NUL 结尾的字符串；缓冲满丢弃尾部，无阻塞等待。
 *  写入期间关中断，退出时无条件开中断；不得用于依赖原中断屏蔽状态的上下文。 */
void rtt_write(const char* str);
/** fmt 为有效 printf 格式串；每次最多输出 127 字节，超长内容截断。
 *  使用栈上缓冲，仍须遵守 rtt_write 的中断上下文限制。 */
void rtt_printf(const char* fmt, ...);

/* ------------------------------ 日志总开关 ------------------------------ */
/* 优先级：编译命令显式定义（CMake 按构建类型注入）> NDEBUG 兜底推断 */
#ifndef ENABLE_DEBUG_LOG
#ifdef NDEBUG
#define ENABLE_DEBUG_LOG 0 /* Release 惯例：定义 NDEBUG，关闭调试日志 */
#else
#define ENABLE_DEBUG_LOG 1 /* 未定义 NDEBUG 视为调试构建，打开日志 */
#endif
#endif

#if ENABLE_DEBUG_LOG

/* ------------------------------ 模块位掩码 ------------------------------ */
#define LOG_MOD_APP    (1u << 0)  /* 启动/任务调度/模式切换/按键分发/看门狗 */
#define LOG_MOD_MEAS   (1u << 1)  /* 测距轮次状态机 */
#define LOG_MOD_RANGER (1u << 2)  /* 激光测距机驱动（DYC-15A 协议） */
#define LOG_MOD_ATT    (1u << 3)  /* 罗盘姿态补偿 + 罗盘驱动 */
#define LOG_MOD_GNSS   (1u << 4)  /* 卫星定位（NMEA 解析） */
#define LOG_MOD_PWR    (1u << 5)  /* 电池/电源/关机流程 */
#define LOG_MOD_THERM  (1u << 6)  /* 极低温加热温控 */
#define LOG_MOD_STORE  (1u << 7)  /* Flash 参数区读写 */
#define LOG_MOD_CALIB  (1u << 8)  /* 三型号校准状态机 */
#define LOG_MOD_BSP    (1u << 9)  /* BSP 底层（ADC 等异常） */

#define LOG_MOD_ALL    0x3FFu

/** 模块过滤掩码：置 1 的模块允许输出；按需屏蔽指定模块的日志 */
#ifndef LOG_MOD_ENABLED
#define LOG_MOD_ENABLED LOG_MOD_ALL
#endif

/* ------------------------------ 级别过滤 ------------------------------ */
#define LOG_LVL_DEBUG 0
#define LOG_LVL_INFO  1
#define LOG_LVL_WARN  2
#define LOG_LVL_ERROR 3

/** 级别阈值：低于该级别的日志不输出（调试期默认全开） */
#ifndef LOG_LEVEL
#define LOG_LEVEL LOG_LVL_DEBUG
#endif

/* ------------------------------ 文件级标签 ------------------------------ */
/** 各 .c 在包含本头前定义 LOG_TAG（如 "MEAS"）与 LOG_MOD_ID（如 LOG_MOD_MEAS） */
#ifndef LOG_TAG
#define LOG_TAG "APP"
#endif
#ifndef LOG_MOD_ID
#define LOG_MOD_ID LOG_MOD_APP
#endif

/** 统一输出实现：模块位与级别均为编译期常量，不满足条件的分支被优化剔除 */
#define LOG_OUT(lvl_chr, lvl_num, fmt, ...)                                   \
    do                                                                        \
    {                                                                         \
        if ((((LOG_MOD_ENABLED) & (LOG_MOD_ID)) != 0u) &&                     \
            ((lvl_num) >= (LOG_LEVEL)))                                        \
        {                                                                     \
            rtt_printf("[" LOG_TAG "][" lvl_chr "] " fmt "\r\n",              \
                       ##__VA_ARGS__);                                        \
        }                                                                     \
    } while (0)

#define LOGD(...) LOG_OUT("D", LOG_LVL_DEBUG, __VA_ARGS__)
#define LOGI(...) LOG_OUT("I", LOG_LVL_INFO, __VA_ARGS__)
#define LOGW(...) LOG_OUT("W", LOG_LVL_WARN, __VA_ARGS__)
#define LOGE(...) LOG_OUT("E", LOG_LVL_ERROR, __VA_ARGS__)

#else /* ENABLE_DEBUG_LOG == 0：Release 全部编译剔除，零开销 */

#define LOGD(...) ((void)0)
#define LOGI(...) ((void)0)
#define LOGW(...) ((void)0)
#define LOGE(...) ((void)0)

#endif /* ENABLE_DEBUG_LOG */

#ifdef __cplusplus
}
#endif

#endif /* RTT_LOG_H */
