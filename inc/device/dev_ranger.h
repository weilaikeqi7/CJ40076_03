/**
 * @file ranger.h
 * @brief TFC-03D 小型激光测距机驱动（UART6 PB0/PB1 重映射，115200 8N1）
 *
 * 协议帧：0xEE 0x16 | 数据长度(1) | 设备码 0x03 | 命令码 | 参数 0~4 | 校验和
 *   数据长度 = 设备码+命令码+参数 的总字节数（2~9）
 *   校验和   = (设备码+命令码+参数) 求和低 8 位
 *   （TFC-03D 与 DYC-15A 的协议 2 完全一致，命令码与距离算法均未变。）
 *
 * 供电策略：PB3 一根线同时控制测距机 VCC 与 POWER_ON（高有效）。
 *   模块 VCC 断开时功耗为 0，故改为**按测距轮次上下电**，不再常供电：
 *     - 一轮开始：ranger_power_up_start() 上电并开始计时；
 *     - 等待 ranger_power_up_ready() 变 true（RANGER_POWER_UP_MS）后才可下发指令；
 *     - 一轮结束：ranger_power_ctl(false) 断电。
 *   连续/测试模式的轮间同样断电，每轮重新上电。
 *
 *   上电等待按 TFC-03D 规格书取值：启动峰值电流持续 ≤300ms，之后响应时间
 *   ≤20ms。旧机型 DYC-15A 需约 1.5s 驱动电容充电，两者不同，不可混用参数。
 *
 * 使用：ranger_init()（任务上下文）-> 主循环调 ranger_poll() ->
 *       轮次状态机按上述时序上下电，经 ranger_try_range_single() 等
 *       非阻塞接口下发命令，从 ranger_get_range() 取回结果。
 * 所有发送接口均为非阻塞 try 语义，由传感器任务独占调用。
 * 上电等待绝不可用 vTaskDelay 实现——轮次状态机在传感器任务内以计时方式
 * 推进，阻塞会同时冻住姿态与 GNSS 的更新。
 */
#ifndef RANGER_H
#define RANGER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/** 目标模式（命令 0x03 参数） */
typedef enum
{
    RANGER_TARGET_FIRST = 0x01, /* 首目标测距 */
    RANGER_TARGET_LAST  = 0x02, /* 末目标测距 */
    RANGER_TARGET_MULTI = 0x03, /* 多目标测距 */
} ranger_target_t;

/** 测距结果状态（首末/单目标模式） */
typedef enum
{
    RANGER_ST_SINGLE     = 0x00, /* 单目标 */
    RANGER_ST_HAS_FRONT  = 0x01, /* 有前目标 */
    RANGER_ST_HAS_BACK   = 0x02, /* 有后目标 */
    RANGER_ST_BOTH       = 0x03, /* 多目标模式：前后目标均有 */
    RANGER_ST_OUT_OF_RANGE = 0x04, /* 超距 */
} ranger_status_t;

/** 测距结果 */
typedef struct
{
    uint8_t  status;      /* 见 ranger_status_t；多目标模式高 4 位为目标编号[0,N-1] */
    uint8_t  target_no;   /* 多目标模式下的结果编号 */
    float    distance_m;  /* 距离，米 */
    uint32_t tick;        /* 更新时间 tick */
    bool     continuous;  /* 来自连续测距(0x04) 还是单次测距(0x02) */
} ranger_range_t;

/** 串口初始化 + 解析状态复位。不再操作电源、不再阻塞等待。
 * 任务上下文调用，启动流程中一次即可。 */
void ranger_init(void);

/** 控制测距机硬件供电（PB3）。on=false 立即断电，不等待。 */
void ranger_power_ctl(bool on);

/** TFC-03D 上电到可接收指令所需时间（ms），由轮次状态机非阻塞计时。 */
#define RANGER_POWER_UP_MS 400U

/** 上电并开始启动计时。重复调用不重置已在进行的计时。 */
void ranger_power_up_start(void);

/** 上电计时是否已满、可以下发指令。断电状态下恒为 false。 */
bool ranger_power_up_ready(void);

/** 喂串口数据解析响应帧，主循环周期调用 */
void ranger_poll(void);

/** 仅传感器任务调用：非阻塞检查指令间隔。返回 false 时未排队/发送指令，
 * 后续轮询重试即可。成功发送 SINGLE 前丢弃旧接收数据。
 * 每次成功调用最多发送 7 个串口字节，发送期间保持中断开启。 */
bool ranger_try_set_target_mode(ranger_target_t mode);
bool ranger_try_range_single(void);

/** 传感器任务调用：清除距离队列、解析半帧和串口接收缓存。 */
void ranger_discard_ranges(void);

/* ------------------------------ 结果读取 ------------------------------ */

/** 取最近一次测距结果；返回 true 表示是新结果（取走后清除新标志） */
bool ranger_get_range(ranger_range_t* out);

#ifdef __cplusplus
}
#endif

#endif /* RANGER_H */
