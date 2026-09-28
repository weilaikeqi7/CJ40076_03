/**
 * @file app_config.h
 * @brief CJ40076 V3 业务层全局配置常量
 *
 * 业务规格来源：CJ40076_测试人员测试手册（V2.0 基线）+ 本版（V3）变更：
 *   - 距离/角度/高程均显示 1 位小数；新断码屏界面
 *   - 三击计数清零立即写 Flash；正常关机和欠压关机都写 Flash
 *   - 电池图标 4 段显示（框 + 3 格条）
 *   - 补偿值显示在高程区（1 位小数），实时生效值回到各自区域
 *   - 高程/距离/航向最高位为特殊笔画段，只需显示 0~3
 *   - 测距机改为按测距轮次上下电（TFC-03D 启动 ≤300ms），降低待机功耗
 *   - 帧间静默统一 200ms 判定一轮结束；单目标只按首目标（F）显示
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include "compass_config.h"

/* ------------------------------ 按键 ------------------------------ */
#define APP_KEY_SCAN_MS        10U   /* 扫描周期 */
#define APP_KEY_DEBOUNCE_MS    30U   /* 消抖 */
#define APP_KEY_MULTICLICK_MS  600U  /* 模式键多击窗口（末次点击后超时生效） */
#define APP_KEY_LONG_MS        3000U /* 电源键长按关机 */
#define APP_KEY_BOTH_LONG_MS   1000U /* 双键同按（设置页切页/保存） */
#define APP_KEY_REPEAT_MS      100U  /* 设置页按住连续调节间隔 */

/* ------------------------------ 测距 ------------------------------ */
#define APP_MEASURE_SILENCE_MS    200U   /* 帧间静默判定一轮结束（统一 200ms） */
#define APP_MEASURE_TIMEOUT_MS    3000U  /* 单轮无回包超时 */
#define APP_MEASURE_CONT_PERIOD_MS 8000U /* 连续模式轮次周期 */
#define APP_MEASURE_TEST_PERIOD_MS 12000U /* 测试模式笔次周期 */

/** 测距无效距离值（整数部分 0xFFFF） */
#define APP_RANGE_INVALID_INT 0xFFFFU

/* ------------------------------ 姿态/罗盘 ------------------------------ */
/** 当前罗盘型号的默认安装补偿（0.01 度）；有效且型号匹配的 Flash 记录可覆盖。 */
#define APP_DEFAULT_PIT_C01 0
#if COMPASS_MODEL == COMPASS_MODEL_JY901B
#define APP_DEFAULT_HIT_C01 9000
#else /* MCP406 和 MCG505 的默认安装补偿 */
#define APP_DEFAULT_HIT_C01 0
#endif
#define APP_DEFAULT_HER_C01 0

/** MCP406/MCG505 手动磁校准的目标采样点数。 */
#define APP_MAG_CAL_TOTAL_SAMPLES 12U

/** 补偿范围（0.01 度）：PIt ±90°，HIt/HEr ±180° */
#define APP_PIT_MAX_C01 9000
#define APP_HIT_MAX_C01 18000
#define APP_HER_MAX_C01 18000

/** LCD 俯仰显示映射：实际 ±85°~±88° 映射为显示 ±85°~±90° */
#define APP_PIT_DISPLAY_MAP_START_C01 8500
#define APP_PIT_DISPLAY_MAP_END_C01   8800

/** 航向显示范围（0.01 度）：0.00°~359.99° */
#define APP_HEADING_PERIOD_C01 36000
#define APP_HEADING_MAX_C01    35999

/** IMU 数据超时（超过则认为姿态无效） */
#define APP_IMU_TIMEOUT_MS 500U
/** GNSS 定位数据超时 */
#define APP_GNSS_TIMEOUT_MS 2500U

/* ------------------------------ 电池 ------------------------------ */
/** ICR18650 电量分档（mV）：4 段显示（框 + 3 格条） */
#define APP_BATT_LVL4_MV 3950U /* >= 3950mV: 满电（框 + 3 格条，约75%~100%） */
#define APP_BATT_LVL3_MV 3750U /* >= 3750mV: 2 格条（约45%~75%） */
#define APP_BATT_LVL2_MV 3550U /* >= 3550mV: 1 格条（约15%~45%） */
                               /* < 3550mV : 仅外框（约0%~15%） */

/** 欠压关机阈值（mV，保护单节 ICR18650 寿命，避免深度过放） */
#define APP_BATT_LOW_OFF_MV 3000U

/* 分档回差（mV）：按档位区分，因为「防抖」与「可达」两个诉求只在高档位冲突。
 *
 * 低电区（升至 2 格 / 3 格）用大回差：测距出光会把电池瞬时拉低
 * 210~330mV（原始采样实测），回差必须与之同量级，否则 3550mV 附近的
 * 1 格报警（外框 1Hz 闪烁）会随负载反复通断。这是回差存在的主要目的。
 *
 * 高电区（升至 4 格）必须用小回差：升档门限 = LVL4 + 回差，取 180mV
 * 则需 4130mV，距满电 4200mV 仅余 70mV。而 4200mV 是开路电压，本机
 * 测距机按需供电、轮间仍有其它负载，带载下达不到 4130mV，会出现
 * 「从 4 格掉下来后本次开机回不去」。50mV 对应 4000mV，余量 200mV。
 *
 * 本分支特有：测距机按轮次上下电后，轮间空闲负载比常供电版本更低，
 * 同一电量下的读数会比旧版偏高约 60mV（测距机待机 0.8W≈245mA 不再常抽）。
 * 即档位门限是在「测距机常供电」基准下标定的，换供电方式后基准变了，
 * 门限值建议实测复核。
 *
 * 注意：降档方向不使用回差（见 app_power.c 中的非对称判定），始终按
 * 原始门限 3950/3750/3550 判定，因此回差只影响升档的难易。 */
#define APP_BATT_HYST_LOW_MV  180U /* 升至 2 格(3550+180=3730) / 3 格(3930) */
#define APP_BATT_HYST_HIGH_MV 50U  /* 升至 4 格(3950+50=4000)，须低于满电电压 */
/** 电池采样周期 */
#define APP_BATT_CHECK_MS 500U

/* --------------------- 带载跌落保护（测距期间） ---------------------
 * 目的：电池已无法带动测距负载时，关机以保护电池与测距机。
 *
 * 判据与静置欠压保护（APP_BATT_LOW_OFF_MV）是两件不同的事：
 *   - 静置欠压  判「还剩多少电」→ 单次读数即关机
 *   - 带载跌落  判「能不能带动这个负载」→ 连续多轮确认后关机
 * 测距出光与测距机上电冲击会把电池瞬时拉低数百 mV（实测 210~330mV，
 * 低电量时更大）。该凹陷不代表过放——电池并未放电到该电压，只是在内阻
 * 上压降。若单次触底即关机，会导致「电池还有电但一测距就关机」的误判。
 *
 * 因此采用连续计数：一轮触底只记一次，连续 APP_BATT_SAG_SHUTDOWN_ROUNDS
 * 轮都触底才关机。正常使用中偶发的瞬态跌落不会累积到该轮数，而电池确实
 * 带不动时会连续每轮触底，很快满足条件。
 *
 * 阈值取值：3000mV 与静置欠压门限一致——均以「单节锂电的安全下限」为准。
 * 未取更低值的原因：低于 3000mV 时 5V 升压可能掉出稳压范围，测距机自身
 * 会先复位（表现为静默、重启即恢复），此时继续测距已无意义。 */
#define APP_BATT_SAG_OFF_MV          3000U /* 轮次内最低电压低于此值即记一次 */
#define APP_BATT_SAG_SHUTDOWN_ROUNDS 3U    /* 连续触底轮数达到即关机 */

/* ------------------------------ 极低温屏幕自适应加热 ------------------------------ */
/** 加热闭环控制步进周期 */
#define APP_HEATER_CTRL_PERIOD_MS   1000U
/** 电池跌落自保门限（带载电压低于此值时强制切断加热，防止拉崩MCU与5V系统） */
#define APP_HEATER_VBAT_SAFE_MV     3150U
/** 加热切断后恢复加热的电压回差门限（滞环，防止 1Hz 打嗝振荡） */
#define APP_HEATER_VBAT_RESUME_MV   3300U
/** 极寒加热起步充裕电压门限 */
#define APP_HEATER_VBAT_RICH_MV     3500U
/** 控温目标门限（0.1℃）：T > 15℃ 彻底关闭；0℃~15℃ 保温；-5℃~0℃ 快速升温；<-5℃ 极寒预热 */
#define APP_HEATER_TEMP_OFF_C10     150   /* 15.0℃ 停温切断 */
#define APP_HEATER_TEMP_WARM_C10    0     /* 0.0℃ 保温门限 */
#define APP_HEATER_TEMP_COLD_C10    (-50) /* -5.0℃ 极寒分界（屏幕工作下限 -10℃，留 5℃ 余量） */
/** 温度滞环（0.1℃）：分界线 ±0.5℃ 内维持上一档，防止 NTC 抖动导致档位来回切 */
#define APP_HEATER_TEMP_HYST_C10    5

/** 各区间 PWM 占空比千分比 */
#define APP_HEATER_DUTY_COLD_HIGH   400U  /* 40% (电压充裕时极寒快速升温) */
#define APP_HEATER_DUTY_COLD_LOW    200U  /* 20% (电压较低时小电流温和预热唤醒) */
#define APP_HEATER_DUTY_WARM_UP     350U  /* 35% (-5℃~0℃ 常规快速升温) */
#define APP_HEATER_DUTY_KEEP_WARM   150U  /* 15% (0℃~15℃ 维持液晶响应) */
/** 冷启动自热占空比：电池电压低于恢复门限时先给电池自热，禁止直接拉加热丝 */
#define APP_HEATER_DUTY_PREWARM     100U  /* 10% 自热档 */
/** 冷启动自热时间（秒）：温度 < -15℃ 且电压低于恢复门限时，先按 10% 预热 */
#define APP_HEATER_PREWARM_SEC      10U

/* --------------------- 低温验证加热排程（可编译开关） --------------------- */
/*
 * 用途：-40℃ 整机验证时，加热丝连续工作 2 小时会耗尽低温电池容量
 *       （3.5Ω 加热丝在 40% 档约 0.42A，2 小时 0.84Ah，接近 -40℃ 下
 *        ICR18650 的可用容量）。改为按时间窗口间歇加热。
 *
 * 时序（自开机计时，单位分钟）：开10 / 停45 / 开20 / 停40 / 开20 / 之后永久停止
 *   合计 135 分钟，加热总时长 50 分钟，较连续加热省电约 60%。
 *   窗口位置已对齐验证检查点（开机、1h、2h 三个时刻均处于加热窗口内）。
 *
 * 窗口内仍完整保留温度闭环分档、电压滞环保护、NTC 失效保护与测距避让；
 * 窗口外仅强制输出 0，不改变任何保护状态。
 *
 * 默认关闭：量产固件行为完全不变。启用方式：
 *   cmake -DENABLE_HEATER_SCHEDULE=ON ...   或   -DENABLE_HEATER_SCHEDULE=1
 */
#ifndef ENABLE_HEATER_SCHEDULE
#define ENABLE_HEATER_SCHEDULE 0
#endif

#define APP_HEAT_SCHED_ON1_MIN   10U  /* 第 1 段加热 */
#define APP_HEAT_SCHED_OFF1_MIN  45U  /* 第 1 段停止 */
#define APP_HEAT_SCHED_ON2_MIN   20U  /* 第 2 段加热（覆盖 1h 检查点） */
#define APP_HEAT_SCHED_OFF2_MIN  40U  /* 第 2 段停止 */
#define APP_HEAT_SCHED_ON3_MIN   20U  /* 第 3 段加热（覆盖 2h 检查点） */

/** 排程总时长（分钟）：超过后不再加热 */
#define APP_HEAT_SCHED_TOTAL_MIN \
    (APP_HEAT_SCHED_ON1_MIN + APP_HEAT_SCHED_OFF1_MIN + \
     APP_HEAT_SCHED_ON2_MIN + APP_HEAT_SCHED_OFF2_MIN + APP_HEAT_SCHED_ON3_MIN)

/* ------------------------------ 计数 ------------------------------ */
#define APP_COUNT_MAX 9999U

/* ------------------------------ 显示交替周期 ------------------------------ */
#define APP_DISP_FE_TOGGLE_FAST_MS 1000U /* 单次/连续模式 F/E 切换 */
#define APP_DISP_FE_TOGGLE_SLOW_MS 2000U /* 多功能/测试模式 F/E 切换 */
#define APP_DISP_LL_TOGGLE_MS     1000U /* 经纬度交替 */
#define APP_DISP_RENDER_MS        100U  /* 渲染周期 */

#endif /* APP_CONFIG_H */
