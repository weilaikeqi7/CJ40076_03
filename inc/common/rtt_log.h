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
 * 全部输出类别统一由 LOG_MOD_ENABLED 位掩码过滤（默认全开）：
 *
 *   模块位（模块生命周期与状态日志，按文件归属）
 *     LOG_MOD_APP    启动/任务调度/模式切换/按键分发/看门狗
 *     LOG_MOD_MEAS   测距轮次状态机
 *     LOG_MOD_RANGER 激光测距机驱动（TFC-03D / DYC-15A 协议 2）
 *     LOG_MOD_ATT    罗盘姿态补偿 + 罗盘驱动
 *     LOG_MOD_GNSS   卫星定位（NMEA 解析）
 *     LOG_MOD_PWR    电池/电源/关机流程
 *     LOG_MOD_THERM  极低温加热温控
 *     LOG_MOD_STORE  Flash 参数区读写
 *     LOG_MOD_CALIB  三型号校准状态机
 *     LOG_MOD_BSP    BSP 底层（ADC 等异常）
 *
 *   设备数据位（三路通讯设备的原始收发 / 解析后数据）
 *     LOG_MOD_CMPS_RAW / LOG_MOD_CMPS_PARSED   电子罗盘
 *     LOG_MOD_RANGER_RAW / LOG_MOD_RANGER_PARSED 激光测距
 *     LOG_MOD_GNSS_RAW / LOG_MOD_GNSS_PARSED   卫星定位
 *
 *   设备数据位是模块位之下的细分：某条设备日志需「模块位 + 设备位」同时置位
 *   才输出（原始数据走 DEBUG 级、解析数据走 INFO 级，可再用 LOG_LEVEL 收窄）。
 *   例：
 *     只看测距与罗盘：#define LOG_MOD_ENABLED (LOG_MOD_MEAS | LOG_MOD_RANGER | LOG_MOD_ATT)
 *     只看 GNSS 原始 NMEA：
 *         #define LOG_MOD_ENABLED (LOG_MOD_GNSS | LOG_MOD_GNSS_RAW)
 *     关掉罗盘原始字节、保留其余：
 *         #define LOG_MOD_ENABLED (LOG_MOD_ALL & ~LOG_MOD_CMPS_RAW)
 *
 * 各 .c 文件在包含本头文件 **之前** 定义本文件的标签与模块位：
 *   #define LOG_TAG   "MEAS"
 *   #define LOG_MOD_ID LOG_MOD_MEAS
 *   #include "rtt_log.h"
 * 未定义时退化为 APP 模块。输出格式：[TAG][级别] 消息\r\n
 *
 * 设备原始数据格式：
 *   二进制协议（罗盘/测距）走 log_hex_dump，十六进制 32 字节/行；
 *   文本协议（GNSS NMEA）走 GNSS_RAW_LINE，%s 输出语句原文。
 * 注意：日志格式化（vsnprintf）耗时较长，禁止在临界区内调用；
 * 罗盘解析位于临界区时先暂存、退出临界区后再打印（见 dev_compass.c）。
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
#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 保留初始化入口；控制块和上行缓冲在静态初始化时就绪。 */
void rtt_log_init(void);
/** str 须为非空、以 NUL 结尾的字符串；缓冲满丢弃尾部，无阻塞等待。
 *  写入期间关中断，退出时无条件开中断；不得用于依赖原中断屏蔽状态的上下文。 */
void rtt_write(const char* str);
/** fmt 为有效 printf 格式串；每次最多输出 255 字节（缓冲 256 字节），超长内容截断。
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

/* ------------------------------ 输出类别位掩码 ------------------------------ */
/* 本组定义位于总开关之外：Release 下具名宏仍可正常展开为空，
 * 且掩码本身是编译期常量，不产生任何代码或数据。 */
#define LOG_MOD_APP    (1u << 0)  /* 启动/任务调度/模式切换/按键分发/看门狗 */
#define LOG_MOD_MEAS   (1u << 1)  /* 测距轮次状态机 */
#define LOG_MOD_RANGER (1u << 2)  /* 激光测距机驱动（TFC-03D / DYC-15A 协议 2） */
#define LOG_MOD_ATT    (1u << 3)  /* 罗盘姿态补偿 + 罗盘驱动 */
#define LOG_MOD_GNSS   (1u << 4)  /* 卫星定位（NMEA 解析） */
#define LOG_MOD_PWR    (1u << 5)  /* 电池/电源/关机流程 */
#define LOG_MOD_THERM  (1u << 6)  /* 极低温加热温控 */
#define LOG_MOD_STORE  (1u << 7)  /* Flash 参数区读写 */
#define LOG_MOD_CALIB  (1u << 8)  /* 三型号校准状态机 */
#define LOG_MOD_BSP    (1u << 9)  /* BSP 底层（ADC 等异常） */

#define LOG_MOD_CMPS_RAW     (1u << 10) /* 电子罗盘：原始收发字节（十六进制） */
#define LOG_MOD_CMPS_PARSED  (1u << 11) /* 电子罗盘：解析后的方位/俯仰/横滚 */
#define LOG_MOD_RANGER_RAW    (1u << 12) /* 激光测距：原始收发帧（十六进制） */
#define LOG_MOD_RANGER_PARSED (1u << 13) /* 激光测距：解析后的距离/自检/错误 */
#define LOG_MOD_GNSS_RAW     (1u << 14) /* 卫星定位：原始 NMEA 语句（ASCII 原文） */
#define LOG_MOD_GNSS_PARSED  (1u << 15) /* 卫星定位：解析后的经纬度/高程/精度 */

#define LOG_MOD_ALL    0xFFFFu

/** 类别过滤掩码：置 1 的类别允许输出；按需屏蔽指定类别 */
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

#if ENABLE_DEBUG_LOG

/** 统一输出实现：掩码位与级别均为编译期常量，不满足条件的分支被优化剔除 */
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

/* 设备数据输出：需「设备数据位 + 本文件模块位」同时置位 */
#define LOG_DEV_OUT(bit, lvl_chr, lvl_num, fmt, ...)                          \
    do                                                                        \
    {                                                                         \
        if ((((LOG_MOD_ENABLED) & (bit)) != 0u) &&                            \
            (((LOG_MOD_ENABLED) & (LOG_MOD_ID)) != 0u) &&                     \
            ((lvl_num) >= (LOG_LEVEL)))                                        \
        {                                                                     \
            rtt_printf("[" LOG_TAG "][" lvl_chr "] " fmt "\r\n",              \
                       ##__VA_ARGS__);                                        \
        }                                                                     \
    } while (0)

#define LOG_DEV_HEX(bit, tag, data, len)                                      \
    do                                                                        \
    {                                                                         \
        if ((((LOG_MOD_ENABLED) & (bit)) != 0u) &&                            \
            (((LOG_MOD_ENABLED) & (LOG_MOD_ID)) != 0u) &&                     \
            (LOG_LVL_DEBUG >= (LOG_LEVEL)))                                    \
        {                                                                     \
            log_hex_dump((tag), (data), (len));                               \
        }                                                                     \
    } while (0)

/** 距离字段渲染缓冲建议大小："99999.999m" + NUL 的余量 */
#define LOG_MM_BUF_SIZE 16U

/** 把「毫米 + 有效标志」渲染成可直接阅读的距离字段，写入调用者缓冲。
 *  无效时输出 "--"，避免把 0 或残留值误读成真实距离。返回 buf。
 *  用法：char d[LOG_MM_BUF_SIZE];
 *        RANG_PARSED("dist: %s", log_mm(d, sizeof(d), item.near_mm, valid)); */
static inline const char* log_mm(char* buf, size_t buf_size, uint32_t mm, int valid)
{
    if (buf == NULL || buf_size == 0U)
    {
        return "";
    }
    if (valid == 0)
    {
        (void)snprintf(buf, buf_size, "--");
    }
    else
    {
        (void)snprintf(buf, buf_size, "%lu.%03lum", (unsigned long)(mm / 1000U),
                       (unsigned long)(mm % 1000U));
    }
    return buf;
}

/** 十六进制转储：每次打印 LOG_DUMP_PER_LINE 字节/行，用于二进制协议的原始收发核对
 *  （电子罗盘、激光测距）。文本协议（GNSS NMEA）直接用 GNSS_RAW_LINE 打印 %s 原文。
 *  static inline 定义在头文件内，不产生外部符号；未使用的编译单元不占用代码。
 *  data 为空或 len 为 0 时不输出。
 *  行缓冲 32*3 = 96 字符 + 标签，不超过 rtt_printf 的 255 字节上限。 */
#define LOG_DUMP_PER_LINE 32U

static inline void log_hex_dump(const char* tag, const uint8_t* data, size_t len)
{
    static const char hex[] = "0123456789ABCDEF";
    char              line[LOG_DUMP_PER_LINE * 3U + 1U];
    size_t            i;
    size_t            pos = 0U;

    if (data == NULL || len == 0U)
    {
        return;
    }

    for (i = 0U; i < len; i++)
    {
        line[pos++] = hex[(data[i] >> 4) & 0x0FU];
        line[pos++] = hex[data[i] & 0x0FU];
        line[pos++] = ' ';

        if (((i + 1U) % LOG_DUMP_PER_LINE) == 0U || (i + 1U) == len)
        {
            line[pos - 1U] = '\0'; /* 去掉行尾空格 */
            rtt_printf("%s %s\r\n", tag, line);
            pos = 0U;
        }
    }
}

#else /* ENABLE_DEBUG_LOG == 0：Release 全部编译剔除，零开销 */

#define LOGD(...) ((void)0)
#define LOGI(...) ((void)0)
#define LOGW(...) ((void)0)
#define LOGE(...) ((void)0)

/** 空实现：保证 Release 未使用的参数不触发 -Wunused-parameter */
static inline void log_hex_dump(const char* tag, const uint8_t* data, size_t len)
{
    (void)tag;
    (void)data;
    (void)len;
}

/** 距离渲染的空实现：仍写入占位符，保证调用点行为与 Debug 一致 */
static inline const char* log_mm(char* buf, size_t buf_size, uint32_t mm, int valid)
{
    (void)mm;
    (void)valid;
    if (buf != NULL && buf_size != 0U)
    {
        (void)snprintf(buf, buf_size, "--");
    }
    return buf != NULL ? buf : "";
}

/* 死代码分支引用参数：仅用于日志的局部变量不会触发 -Wunused 告警，
 * 该分支被常量折叠后不产生任何指令。 */
#define LOG_DEV_OUT(bit, lvl_chr, lvl_num, ...)                               \
    do                                                                        \
    {                                                                         \
        (void)(bit);                                                          \
        if (0)                                                                \
        {                                                                     \
            rtt_printf(__VA_ARGS__);                                          \
        }                                                                     \
    } while (0)

#define LOG_DEV_HEX(bit, tag, data, len)                                      \
    do                                                                        \
    {                                                                         \
        (void)(bit);                                                          \
        if (0)                                                                \
        {                                                                     \
            log_hex_dump((tag), (data), (len));                               \
        }                                                                     \
    } while (0)

#endif /* ENABLE_DEBUG_LOG */

/* 设备原始/解析数据具名宏：无论总开关如何均可用。
 * 二进制协议用 *_RAW_HEX（十六进制转储），文本协议用 GNSS_RAW_LINE（NMEA 原文 %s）。 */
#define CMPS_RAW_HEX(tag, data, len)  LOG_DEV_HEX(LOG_MOD_CMPS_RAW, tag, data, len)
#define CMPS_PARSED(...)              LOG_DEV_OUT(LOG_MOD_CMPS_PARSED, "I", LOG_LVL_INFO, __VA_ARGS__)
#define RANG_RAW_HEX(tag, data, len)  LOG_DEV_HEX(LOG_MOD_RANGER_RAW, tag, data, len)
#define RANG_PARSED(...)              LOG_DEV_OUT(LOG_MOD_RANGER_PARSED, "I", LOG_LVL_INFO, __VA_ARGS__)
#define GNSS_RAW_LINE(...)            LOG_DEV_OUT(LOG_MOD_GNSS_RAW, "D", LOG_LVL_DEBUG, __VA_ARGS__)
#define GNSS_PARSED(...)              LOG_DEV_OUT(LOG_MOD_GNSS_PARSED, "I", LOG_LVL_INFO, __VA_ARGS__)

#ifdef __cplusplus
}
#endif

#endif /* RTT_LOG_H */
