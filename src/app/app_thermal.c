/**
 * @file app_thermal.c
 * @brief 极低温环境（-40°C）屏幕加热与热管理闭环控制实现
 *
 * 针对 -40°C + ICR18650 的特性：
 *   1. 电池内阻剧增，加热瞬间电压跌落 -> 电压滞环（3150 断 / 3300 恢复）防止 1Hz 打嗝；
 *   2. 冷启动电池未自热 -> 先 10% 自热 N 秒，电压回升后再升档；
 *   3. NTC 在 -40℃ 分辨率低 -> 温度滞环 ±0.5℃ 防档位抖动；
 *   4. 屏幕工作下限 -10℃ -> 快速升温区上移到 -5℃，留 5℃ 余量。
 */
#include "app_thermal.h"

#include "app_config.h"
#include "app_measure.h"
#include "bsp_adc.h"
#include "dev_heater.h"

#define LOG_TAG "THRM"
#define LOG_MOD_ID LOG_MOD_THERM
#include "rtt_log.h"

/** 加热当前是否被电压保护切断（带滞环） */
static bool     s_volt_cut;
/** 冷启动自热剩余秒数 */
static uint8_t  s_prewarm_left;
/** 上一拍是否处于"极寒 + 电压偏低 + 未被切断"，用于自热计时的上升沿检测 */
static bool     s_cold_low;
/** 上一次的档位（仅用于温度滞环，不再兼作自热边沿判据） */
static uint16_t s_last_duty;
/** 当前实际下发的占空比（千分比），供采样暂停/恢复使用 */
static uint16_t s_cur_duty;
/** 是否完成初始化（防止上电顺序中先于 TIM4 初始化被调用） */
static bool     s_inited;

#if ENABLE_HEATER_SCHEDULE
/** 排程已运行秒数（自 app_thermal_init 起算，本函数每 1s 被调用一次） */
static uint32_t s_sched_sec;
/** 上一次的窗口状态，仅用于打印状态翻转 */
static bool     s_sched_last_on = true;

/**
 * @brief 低温验证加热排程：判断给定时刻是否处于加热窗口内
 * @param elapsed_sec 自开机起的秒数
 * @return true = 允许加热；false = 窗口外（强制停加热）
 *
 * 时序（分钟）：开10 / 停45 / 开20 / 停40 / 开20 / 之后永久停止。
 * 超过 APP_HEAT_SCHED_TOTAL_MIN(135) 后恒为 false。
 */
static bool heat_schedule_window(uint32_t elapsed_sec)
{
    const uint32_t m    = elapsed_sec / 60U;
    const uint32_t off1 = APP_HEAT_SCHED_ON1_MIN;                              /*  10 */
    const uint32_t on2  = off1 + APP_HEAT_SCHED_OFF1_MIN;                      /*  55 */
    const uint32_t off2 = on2 + APP_HEAT_SCHED_ON2_MIN;                        /*  75 */
    const uint32_t on3  = off2 + APP_HEAT_SCHED_OFF2_MIN;                      /* 115 */
    const uint32_t end  = on3 + APP_HEAT_SCHED_ON3_MIN;                        /* 135 */

    if (m < off1) { return true;  }   /*   0~ 10min：加热 */
    if (m < on2)  { return false; }   /*  10~ 55min：停止 */
    if (m < off2) { return true;  }   /*  55~ 75min：加热（含 1h 检查点） */
    if (m < on3)  { return false; }   /*  75~115min：停止 */
    if (m < end)  { return true;  }   /* 115~135min：加热（含 2h 检查点） */
    return false;                     /* 135min 之后：永久停止 */
}
#endif /* ENABLE_HEATER_SCHEDULE */

/** 档位变化时打印温控决策（t: 0.1℃ 温度，vbat: mV，duty: 千分比） */
static void thermal_log_duty(int16_t temp_c10, uint32_t vbat_mv, uint16_t duty)
{
    static uint16_t s_last_logged = 0xFFFFU;
    (void)temp_c10;
    (void)vbat_mv;
    if (duty != s_last_logged)
    {
        s_last_logged = duty;
        LOGI("heat: t=%ld.%ldC vbat=%umV duty=%u/1000",
             (long)(temp_c10 / 10),
             (temp_c10 % 10) < 0 ? -(long)(temp_c10 % 10) : (long)(temp_c10 % 10),
             (unsigned)vbat_mv, (unsigned)duty);
    }
}

void app_thermal_init(void)
{
    dev_heater_init();
    s_volt_cut     = false;
    s_prewarm_left = 0U;
    s_cold_low     = false;
    s_last_duty    = 0U;
    s_cur_duty     = 0U;
    s_inited       = true;
#if ENABLE_HEATER_SCHEDULE
    /* 排程自开机起计时 */
    s_sched_sec     = 0U;
    s_sched_last_on = true;
    LOGI("heat schedule ON: %u/%u/%u/%u/%u min, total %umin",
         (unsigned)APP_HEAT_SCHED_ON1_MIN, (unsigned)APP_HEAT_SCHED_OFF1_MIN,
         (unsigned)APP_HEAT_SCHED_ON2_MIN, (unsigned)APP_HEAT_SCHED_OFF2_MIN,
         (unsigned)APP_HEAT_SCHED_ON3_MIN, (unsigned)APP_HEAT_SCHED_TOTAL_MIN);
#endif
}

void app_thermal_off(void)
{
    dev_heater_off();
    s_volt_cut     = false;
    s_prewarm_left = 0U;
    s_cold_low     = false;
    s_last_duty    = 0U;
    s_cur_duty     = 0U;
}

void app_thermal_pause(void)
{
    if (!s_inited || s_cur_duty == 0U)
    {
        return;
    }
    dev_heater_set_power(0U);
}

void app_thermal_resume(void)
{
    if (!s_inited || s_cur_duty == 0U)
    {
        return;
    }
    dev_heater_set_power(s_cur_duty);
}

void app_thermal_step(uint32_t vbat_mv)
{
    int16_t  temp_c10 = bsp_ntc_temperature_c10();
    uint16_t duty     = 0U;

    /* 温度换算返回无效标记时立即关闭；不使用失效读数继续计算占空比。 */
    if (temp_c10 == BSP_TEMP_INVALID)
    {
        LOGW("NTC invalid, heater off");
        dev_heater_off();
        s_volt_cut     = false;
        s_prewarm_left = 0U;
        s_cold_low     = false;
        s_last_duty    = 0U;
        s_cur_duty     = 0U;
        return;
    }

    /* 电池电压滞环：3150mV 切断，3300mV 才允许恢复，防止 -40℃ 下 1Hz 打嗝 */
    if (vbat_mv < APP_HEATER_VBAT_SAFE_MV)
    {
        if (!s_volt_cut)
        {
            LOGW("heater CUT: vbat %umV < %umV", (unsigned)vbat_mv,
                 (unsigned)APP_HEATER_VBAT_SAFE_MV);
        }
        s_volt_cut = true;
    }
    else if (vbat_mv >= APP_HEATER_VBAT_RESUME_MV)
    {
        if (s_volt_cut)
        {
            LOGI("heater RESUME: vbat %umV >= %umV", (unsigned)vbat_mv,
                 (unsigned)APP_HEATER_VBAT_RESUME_MV);
        }
        s_volt_cut = false;
    }

    /* 自热计时重置：进入"极寒 + 电压偏低"时重新计时，由下一拍起走 10% 小电流。
     *
     * 判据是该状态的上升沿，而非温度滞环共用的 s_last_duty。极寒区里档位恒非零
     * （COLD_LOW/COLD_HIGH），s_last_duty 永远不会回到 0；旧实现用
     * "s_last_duty == 0" 当边沿，实际退化成每次上电只自热一次，电压再次跌落时
     * 无法重新自热，注释里的"下次掉压时可用"从未成立。
     *
     * 被电压保护切断时视为离开该状态，因此"跌到 3150mV 以下 → 回升到 3300mV"
     * 会重新触发一次自热：滞环负责止住打嗝，自热负责让电池缓过来，两者配套。
     *
     * 本块必须位于下方 s_volt_cut 提前 return 之前（否则切断期间状态冻结，恢复时
     * 构不成上升沿），也必须位于自热分支之前（自热分支提前 return，不更新任何
     * 档位状态，放其后会让第一秒先按 COLD_LOW 打满 20%）。 */
    {
        bool cold_low = !s_volt_cut && (temp_c10 < APP_HEATER_TEMP_COLD_C10) &&
                        (vbat_mv < APP_HEATER_VBAT_RICH_MV);

        if (cold_low && !s_cold_low)
        {
            s_prewarm_left = APP_HEATER_PREWARM_SEC;
        }
        s_cold_low = cold_low;
    }

    if (s_volt_cut)
    {
        s_cur_duty = 0U;
        thermal_log_duty(temp_c10, vbat_mv, 0U);
        dev_heater_off();
        return;
    }

#if ENABLE_HEATER_SCHEDULE
    /* 低温验证排程闸门：窗口外强制停加热，窗口内继续走下方温度闭环。
     * 位置说明：放在电压保护之后，保证 s_volt_cut 状态仍被正常维护；
     *           放在测距避让之前，保证窗口外不会因测距反而点亮加热丝。 */
    {
        bool in_window = heat_schedule_window(s_sched_sec);

        if (in_window != s_sched_last_on)
        {
            s_sched_last_on = in_window;
            LOGI("heat schedule: %s at %umin", in_window ? "ON" : "OFF",
                 (unsigned)(s_sched_sec / 60U));
        }
        /* 本函数每 APP_HEATER_CTRL_PERIOD_MS(1000ms) 调用一次。
         * 超过排程总时长后停止累加，避免无意义的计数增长。 */
        if (s_sched_sec < (APP_HEAT_SCHED_TOTAL_MIN * 60U))
        {
            s_sched_sec++;
        }

        if (!in_window)
        {
            s_cur_duty = 0U;
            thermal_log_duty(temp_c10, vbat_mv, 0U);
            dev_heater_off();
            return;
        }
    }
#endif /* ENABLE_HEATER_SCHEDULE */

    /* 测距轮次进行中：激光脉冲电流优先级最高，加热强制降到最低档，
       防止 3.5Ω 加热丝与激光同时拉载导致 -40℃ 电池电压崩塌、整机欠压关机。
       仅压低“本就需要加热”的档位；温度已高于停止门限（>15.5℃）时维持关闭，
       不得因测距反而点亮加热丝。 */
    if (measure_round_active())
    {
        if (temp_c10 >= APP_HEATER_TEMP_OFF_C10 + APP_HEATER_TEMP_HYST_C10)
        {
            s_cur_duty = 0U;
            thermal_log_duty(temp_c10, vbat_mv, 0U);
            dev_heater_off();
            return;
        }
        duty   = APP_HEATER_DUTY_PREWARM;
        s_cur_duty = duty;
        thermal_log_duty(temp_c10, vbat_mv, duty);
        dev_heater_set_power(duty);
        return;
    }

    /* 冷启动自热：-5℃ 以下且电压偏低时，先给电池 10% 小电流自热，再升档 */
    if (temp_c10 < APP_HEATER_TEMP_COLD_C10 && vbat_mv < APP_HEATER_VBAT_RICH_MV &&
        s_prewarm_left > 0U)
    {
        duty = APP_HEATER_DUTY_PREWARM;
        if (s_prewarm_left == APP_HEATER_PREWARM_SEC)
        {
            LOGI("prewarm start: %us self-heat", (unsigned)APP_HEATER_PREWARM_SEC);
        }
        s_prewarm_left--;
        s_cur_duty = duty;
        thermal_log_duty(temp_c10, vbat_mv, duty);
        dev_heater_set_power(duty);
        return;
    }

    /* 温度分级自适应调节，带 ±0.5℃ 滞环：NTC 在 -40℃ 附近每 1℃ 只有 3~4 个
     * ADC 码，分界线附近读数抖动会导致档位来回切、加热忽大忽小。规则：
     * 升档要求温度高出分界线 0.5℃，降档要求低出 0.5℃，带内维持上一档。 */
    if (temp_c10 >= APP_HEATER_TEMP_OFF_C10 + APP_HEATER_TEMP_HYST_C10)
    {
        duty = 0U;                                   /* > 15.5℃：彻底关闭 */
    }
    else if (temp_c10 >= APP_HEATER_TEMP_OFF_C10 - APP_HEATER_TEMP_HYST_C10)
    {
        duty = (s_last_duty == APP_HEATER_DUTY_KEEP_WARM ||
                s_last_duty == APP_HEATER_DUTY_WARM_UP ||
                s_last_duty == APP_HEATER_DUTY_COLD_HIGH ||
                s_last_duty == APP_HEATER_DUTY_COLD_LOW ||
                s_last_duty == APP_HEATER_DUTY_PREWARM)
                   ? s_last_duty                     /* 14.5~15.5℃ 带内：维持 */
                   : APP_HEATER_DUTY_KEEP_WARM;      /* 冷启动在此带：保温 */
    }
    else if (temp_c10 >= APP_HEATER_TEMP_WARM_C10 + APP_HEATER_TEMP_HYST_C10)
    {
        duty = APP_HEATER_DUTY_KEEP_WARM;            /* 0.5~14.5℃：保温 */
    }
    else if (temp_c10 >= APP_HEATER_TEMP_WARM_C10 - APP_HEATER_TEMP_HYST_C10)
    {
        duty = (s_last_duty == APP_HEATER_DUTY_WARM_UP ||
                s_last_duty == APP_HEATER_DUTY_COLD_HIGH ||
                s_last_duty == APP_HEATER_DUTY_COLD_LOW ||
                s_last_duty == APP_HEATER_DUTY_PREWARM)
                   ? s_last_duty                     /* -0.5~0.5℃ 带内：维持 */
                   : APP_HEATER_DUTY_WARM_UP;        /* 从高温降到此带：升温 */
    }
    else if (temp_c10 >= APP_HEATER_TEMP_COLD_C10 + APP_HEATER_TEMP_HYST_C10)
    {
        duty = APP_HEATER_DUTY_WARM_UP;              /* -4.5~-0.5℃：快速升温 */
    }
    else if (temp_c10 >= APP_HEATER_TEMP_COLD_C10 - APP_HEATER_TEMP_HYST_C10)
    {
        duty = (s_last_duty == APP_HEATER_DUTY_COLD_HIGH ||
                s_last_duty == APP_HEATER_DUTY_COLD_LOW ||
                s_last_duty == APP_HEATER_DUTY_PREWARM)
                   ? s_last_duty                     /* -5.5~-4.5℃ 带内：维持 */
                   : APP_HEATER_DUTY_COLD_LOW;       /* 从保温降到此带：极寒低档 */
    }
    else
    {
        /* < -5.5℃（极寒至 -40℃）：根据电池充裕程度自适应 */
        if (vbat_mv >= APP_HEATER_VBAT_RICH_MV)
        {
            duty = APP_HEATER_DUTY_COLD_HIGH;
        }
        else
        {
            duty = APP_HEATER_DUTY_COLD_LOW;
        }
    }

    s_last_duty = duty;
    s_cur_duty  = duty;
    thermal_log_duty(temp_c10, vbat_mv, duty);
    dev_heater_set_power(duty);
}
