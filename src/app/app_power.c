/**
 * @file app_power.c
 * @brief 系统电源管理、ICR18650 电池状态监测与安全软关机实现
 */
#include "app_power.h"

#include "app.h"
#include "app_calib.h"
#include "app_config.h"
#include "app_measure.h"
#include "app_store.h"
#include "app_thermal.h"
#include "bsp_adc.h"
#include "bsp_gpio.h"
#include "bsp_iwdg.h"
#include "dev_compass.h"
#include "dev_display.h"
#include "dev_gnss.h"
#include "dev_ranger.h"

#include "FreeRTOS.h"
#include "task.h"

#define LOG_TAG "PWR"
#define LOG_MOD_ID LOG_MOD_PWR
#include "rtt_log.h"

static uint32_t s_batt_mv  = 4200U;
static uint8_t  s_batt_lvl = 4U;
static volatile bool s_shutting_down;

void app_power_init(void)
{
    s_batt_mv  = bsp_battery_mv();
    s_batt_lvl = 0U; /* 置 0 使首次 check 时执行无滞环快速初始化 */
    app_power_check();
}

void app_power_check(void)
{
    uint32_t mv;
    uint8_t  lvl;

    /* 测距轮次进行中直接跳过本次判定，保留上一拍状态。
     *
     * 本分支按需供电后一轮包含三段负载，全部落在 measure_round_active()
     * 窗口内（round_begin() 置位、round_publish() 清除）：
     *   1) ST_POWER_UP 约 400ms：测距机启动冲击 ≤600mA@5V（持续 ≤300ms）
     *   2) ST_SETUP / ST_COMMAND_WAIT 约 40ms：通信
     *   3) ST_ROUND 约 230ms：激光出光
     * 折算到电池侧峰值约 0.8~1.0A，实测把电池瞬时拉低 210~330mV，
     * 而档位回差远小于此、欠压门限仅 3000mV，后果有两个：
     *   - 边界附近格数随负载来回跳（1 格 1Hz 闪烁尤其扰人）；
     *   - 电池放到约 3300mV 时叠上凹陷会跌破 3000mV，被误判欠压直接关机。
     * 6 点去极值滤波在此无效：6 次采样只跨约 100μs，远短于上述负载，
     * 要么全落在凹陷内、要么全在外。
     *
     * 关于「欠压是否也该跳过」：跳过是整个判定（含关机判据），这是物理上
     * 正确的做法而非妥协——欠压与档位用的是同一个读数，无法分开。更重要的
     * 是：用凹陷中的读数判过放本身就是错的。3300mV 的电池并未过放，它只是
     * 在承受瞬态负载；此时关机属于误判。判断过放应使用静置/轻载电压，
     * 那才反映真实剩余容量。
     *
     * 延迟量：轮次约 650ms，加上 T_PWR 的 500ms 周期，最坏约 1.15s 才补检
     * 一次。设备电流约 250mA，从 3000mV 掉到危险区需数十秒，该延迟对防止
     * 过放没有实际影响。
     *
     * 用 measure_round_active()（仅轮次内为真）而非 measure_is_running()
     * （连续/测试模式会话期恒为真，会导致长期不检测）。 */
    if (measure_round_active())
    {
        return;
    }

    /* 采样前暂停加热 PWM：3.5Ω 加热丝导通电流会显著拉低电池电压，
       暂停约 6 点滤波采样的几毫秒对屏幕温度无影响（热惯性以分钟计）。 */
    app_thermal_pause();
    mv = bsp_battery_mv();
    app_thermal_resume();

    if (mv == 0U)
    {
        LOGE("batt adc read invalid, keep last state");
    }

    taskENTER_CRITICAL();
    s_batt_mv = mv;
    lvl       = s_batt_lvl;

    if (lvl == 0U)
    {
        /* 初次采样无滞环初始化 */
        if (mv >= APP_BATT_LVL4_MV)
        {
            s_batt_lvl = 4U;
        }
        else if (mv >= APP_BATT_LVL3_MV)
        {
            s_batt_lvl = 3U;
        }
        else if (mv >= APP_BATT_LVL2_MV)
        {
            s_batt_lvl = 2U;
        }
        else
        {
            s_batt_lvl = 1U;
        }
    }
    else
    {
        /* 带回差的分档判定：升级需额外超出回差门限，降级保持原门限。
         * 回差按档位区分：升至 4 格用小回差（大回差会因满电电压不足而
         * 升不上去），升至 2/3 格用大回差挡住测距造成的负载假降级。
         * 详见 app_config.h 中 APP_BATT_HYST_*_MV 的说明。 */
        if (mv >= (APP_BATT_LVL4_MV + (lvl < 4U ? APP_BATT_HYST_HIGH_MV : 0U)))
        {
            s_batt_lvl = 4U;
        }
        else if (mv >= (APP_BATT_LVL3_MV + (lvl < 3U ? APP_BATT_HYST_LOW_MV : 0U)))
        {
            s_batt_lvl = 3U;
        }
        else if (mv >= (APP_BATT_LVL2_MV + (lvl < 2U ? APP_BATT_HYST_LOW_MV : 0U)))
        {
            s_batt_lvl = 2U;
        }
        else
        {
            s_batt_lvl = 1U;
        }
    }
    taskEXIT_CRITICAL();

    /* 档位变化才打印，避免 500ms 周期刷屏 */
    if (mv != 0U && s_batt_lvl != lvl)
    {
        LOGI("batt: %umV lvl %u->%u", (unsigned)mv, (unsigned)lvl, (unsigned)s_batt_lvl);
    }

    /* 欠压保护：低于 3000mV 自动关机防过放 */
    if (mv < APP_BATT_LOW_OFF_MV)
    {
        LOGW("undervoltage %umV < %umV, shutdown", (unsigned)mv,
             (unsigned)APP_BATT_LOW_OFF_MV);
        app_power_shutdown();
    }
}

uint32_t app_power_get_batt_mv(void)
{
    return s_batt_mv;
}

uint8_t app_power_get_batt_lvl(void)
{
    return s_batt_lvl;
}

bool app_power_is_shutting_down(void)
{
    return s_shutting_down;
}

void app_power_shutdown(void)
{
    /* 先锁存关机并停止其他任务，阻止旧的上电或校准流程恢复执行。 */
    taskENTER_CRITICAL();
    s_shutting_down = true;
    app_stop_tasks();
    taskEXIT_CRITICAL();

    /* 此后仅当前任务执行收尾，串口、屏幕与外设供电不会被其他任务重启。 */
    LOGI("shutdown begin (batt=%umV)", (unsigned)s_batt_mv);

    /* 磁场校准中关机视为放弃本轮，不发送结束或保存命令。 */
    if (calib_mag_in_progress())
    {
        LOGW("shutdown during mag cal: abandoned, no save cmd");
    }

    if (store_save_count()) /* 正常关机与欠压关机均保存计数 */
    {
        LOGI("count %lu saved", (unsigned long)store_get_count());
    }
    else
    {
        LOGE("count save FAILED");
    }

    lcd_power_off();            /* 先 DISP=0 再断屏电 */
    ranger_power_ctl(false);    /* 测距机下电 */
    compass_power_ctl(false);   /* 电子罗盘下电 */
    gnss_power_ctl(false);      /* 卫星定位下电 */
    app_thermal_off();          /* 加热丝强制切断 */

    LOGI("peripherals off, releasing power hold");
    bsp_power_hold_ctrl(false); /* 释放 PB12，切断整机总电源 */
    while (1)
    {
        /* 关机等待掉电死循环中持续喂狗，防止板载电容残余电压放电期间看门狗超时误触发复位重启 */
        bsp_iwdg_feed();
        for (volatile uint32_t i = 0U; i < 50000U; i++)
        {
            __NOP();
        }
    }
}
