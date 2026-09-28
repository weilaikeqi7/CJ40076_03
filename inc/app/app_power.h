/**
 * @file app_power.h
 * @brief 系统电源管理、ICR18650 电池状态监测与安全软关机
 */
#ifndef APP_POWER_H
#define APP_POWER_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief 初始化电源管理模块状态
 */
void app_power_init(void);

/**
 * @brief 周期性检查电池电量（500ms 周期在 T_PWR 中调用）。
 *        执行滞环比较，更新 4 档电量状态，并在欠压 (<3.0V) 时自动触发关机保护。
 */
void app_power_check(void);

/**
 * @brief 获取当前带载滤波电池电压，单位 mV
 */
uint32_t app_power_get_batt_mv(void);

/**
 * @brief 获取当前电池电量档位（1~4）：
 *        4 = 满电 3 格条 (>=3950mV)
 *        3 = 良好 2 格条 (>=3750mV)
 *        2 = 偏低 1 格条 (>=3550mV)
 *        1 = 濒危 仅外框且1Hz闪烁 (<3550mV)
 */
uint8_t app_power_get_batt_lvl(void);

/** 关机开始后保持为 true，直到复位；禁止任务再次开启外设或提交校准命令。 */
bool app_power_is_shutting_down(void);

/**
 * @brief 执行整机安全软关机下电流程：
 *        1. 记录关机日志并持久化保存测量累计计数至 Flash；
 *        2. 按照硬件保护顺序依次关闭显示屏(先DISP=0)、测距机、电子罗盘、GNSS及加热丝；
 *        3. 释放 PB12 电源保持脚，切断整机总电源回路并停机。
 */
void app_power_shutdown(void);

/* --------------------- 带载跌落保护（测距期间） ---------------------
 * 由测距轮次状态机驱动，用于判断「电池还能否带动测距负载」：
 *
 *   round_begin()    -> app_power_sag_begin()   开始本轮采样
 *   轮次内每 10ms     -> app_power_sag_sample()  累加最低电压
 *   round_publish()  -> app_power_sag_end()     结算本轮并判断是否关机
 *
 * 为什么不能放在 app_power_check()：它以 500ms 周期运行，可能整轮都错过
 * 测距出光窗口；且该函数在轮次内已提前 return（避免凹陷污染档位判定）。
 *
 * 采样必须使用不滤波的单次转换（bsp_adc_read_raw）。6 点去极值平均滤波会
 * 剔除最大值与最小值，恰好把出光造成的瞬态凹陷滤掉，无法用于本判据。 */

/** 开始本轮带载采样（round_begin 时调用，此时测距机尚未上电出光） */
void app_power_sag_begin(void);

/** 轮次内周期采样并记录最低电压（10ms 周期，与 measure_poll 同步） */
void app_power_sag_sample(void);

/** 结算本轮：判断是否连续多轮触底，必要时关机（round_publish 时调用） */
void app_power_sag_end(void);

/** 放弃本轮采样（轮次被取消/切模式时调用）。
 *  被截断的轮次数据不完整，不计入连续轮数，也不改变已有计数。 */
void app_power_sag_abort(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_POWER_H */
