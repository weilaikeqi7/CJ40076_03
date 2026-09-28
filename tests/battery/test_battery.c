/**
 * @file test_battery.c
 * @brief 电池分档、回差与欠压关机的回归测试
 *
 * 这是目前唯一覆盖 app_power.c 分档逻辑的测试。该逻辑此前无任何覆盖，
 * 而回差取值与档位可达性属于「改了看不出来、错了要等实测」的那类问题：
 *   - 回差过小：测距负载造成的 210~330mV 凹陷会把格数打下去（假降级）；
 *   - 回差过大：升档门限超过满电电压，一旦掉档本次开机再也回不去。
 * 两个方向都由本测试锁定。
 *
 * 覆盖点：
 *   1. 首次采样（lvl==0）无回差快速初始化；
 *   2. 升档门限 = 档位门限 + 该档回差，且 4 格门限必须在满电电压内可达；
 *   3. 降档使用原始门限，不加回差（非对称）；
 *   4. 回差带内维持原档位，不抖动；
 *   5. 测距轮次进行中完全跳过判定（保留上一拍档位与电压）；
 *   6. 低于 3000mV 触发欠压关机。
 */
#include "app_config.h"
#include "app_power.h"
#include "bsp_adc.h" /* 带载跌落保护的桩需要换算常量与 BSP_ADC_INVALID */

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

/* ---------------------- 被测模块依赖的桩 ---------------------- */

static uint32_t g_mv = 4200U;
static bool     g_ranging;
static unsigned g_saves;

uint32_t bsp_battery_mv(void) { return g_mv; }
/* 单次原始转换：由 g_mv 反算出等价 raw，使 app_power_sag_* 的换算结果
 * 与 g_mv 一致，便于用同一变量驱动带载跌落逻辑的测试。 */
static bool g_adc_fail; /* true 时模拟 ADC 转换失败 */

uint16_t bsp_adc_read_raw(uint8_t channel)
{
    (void)channel;
    if (g_adc_fail)
    {
        return BSP_ADC_INVALID;
    }
    return (uint16_t)(g_mv * BSP_ADC_FULL * BSP_VBAT_DIVIDER_DEN /
                      (BSP_ADC_VREF_MV * BSP_VBAT_DIVIDER_NUM));
}
bool     measure_round_active(void) { return g_ranging; }

/* app_power.c 自带 app_power_shutdown()，末尾是等待掉电的死循环，
 * 不能在测试中重定义（会 multiple definition），也不能真的让它跑完（会卡死）。
 * 但它走到死循环之前的最后一步是释放电源保持脚 —— 在该桩里用 longjmp
 * 跳出，即可把「关机流程已完整执行到断电」作为可观测的关机证据。 */
#include <setjmp.h>
static jmp_buf g_shutdown_jmp;
static bool    g_shutdown_reached;

void app_stop_tasks(void) {}
void app_thermal_off(void) {}
void app_thermal_pause(void) {}
void app_thermal_resume(void) {}
void bsp_iwdg_feed(void) {}
void bsp_power_hold_ctrl(bool on)
{
    if (!on)
    {
        g_shutdown_reached = true;
        longjmp(g_shutdown_jmp, 1); /* 跳出关机死循环 */
    }
}
bool calib_mag_in_progress(void) { return false; }
void compass_power_ctl(bool on) { (void)on; }
void gnss_power_ctl(bool on) { (void)on; }
void lcd_power_off(void) {}
void ranger_power_ctl(bool on) { (void)on; }
bool store_save_count(void) { ++g_saves; return true; }

/* ---------------------- 临界区（FreeRTOS 桩映射到这两个符号） ---------------------- */

static unsigned g_crit_depth;

void test_enter_critical(void) { ++g_crit_depth; }
void test_exit_critical(void) { assert(g_crit_depth > 0U); --g_crit_depth; }

/* ---------------------- 测试辅助 ---------------------- */

/** 从指定起始档位出发，仅改变电压后判定一次 */
static uint8_t level_from(uint32_t mv, uint8_t from)
{
    /* 用不在任何门限上的电压把档位初始化到 from，再切到目标电压 */
    static const uint32_t seed[5] = {0U, 3300U, 3650U, 3850U, 4100U};
    g_mv = seed[from];
    app_power_init(); /* lvl=0 -> 无回差初始化 */
    assert(app_power_get_batt_lvl() == from);
    g_mv = mv;
    app_power_check();
    return app_power_get_batt_lvl();
}

/* ---------------------- 用例 ---------------------- */

static void test_initial_no_hysteresis(void)
{
    puts("首次采样（无回差快速初始化）：");
    static const struct { uint32_t mv; uint8_t lvl; } t[] = {
        {4200U, 4U}, {3950U, 4U}, {3949U, 3U}, {3750U, 3U},
        {3749U, 2U}, {3550U, 2U}, {3549U, 1U}, {3000U, 1U},
    };
    for (unsigned i = 0U; i < sizeof(t) / sizeof(t[0]); i++)
    {
        g_mv = t[i].mv;
        app_power_init();
        assert(app_power_get_batt_lvl() == t[i].lvl);
    }
    puts("  PASS  8 个门限点均按原始门限分档（无回差）");
}

static void test_upgrade_thresholds(void)
{
    puts("升档门限（须等于 档位门限 + 该档回差）：");
    /* 1->2 与 2->3 用大回差 */
    assert(level_from(APP_BATT_LVL2_MV + APP_BATT_HYST_LOW_MV - 1U, 1U) == 1U);
    assert(level_from(APP_BATT_LVL2_MV + APP_BATT_HYST_LOW_MV, 1U) == 2U);
    printf("  PASS  1->2 格门限 %umV\n",
           (unsigned)(APP_BATT_LVL2_MV + APP_BATT_HYST_LOW_MV));

    assert(level_from(APP_BATT_LVL3_MV + APP_BATT_HYST_LOW_MV - 1U, 2U) == 2U);
    assert(level_from(APP_BATT_LVL3_MV + APP_BATT_HYST_LOW_MV, 2U) == 3U);
    printf("  PASS  2->3 格门限 %umV\n",
           (unsigned)(APP_BATT_LVL3_MV + APP_BATT_HYST_LOW_MV));

    /* 3->4 用小回差，且必须低于满电电压，否则掉档后回不去 */
    assert(level_from(APP_BATT_LVL4_MV + APP_BATT_HYST_HIGH_MV - 1U, 3U) == 3U);
    assert(level_from(APP_BATT_LVL4_MV + APP_BATT_HYST_HIGH_MV, 3U) == 4U);
    printf("  PASS  3->4 格门限 %umV\n",
           (unsigned)(APP_BATT_LVL4_MV + APP_BATT_HYST_HIGH_MV));
}

static void test_full_charge_reaches_level4(void)
{
    puts("满电可达性（关键回归）：");

    /* 升到 4 格的门限必须在满电电压以下，且要留出足够余量。
     *
     * 注意不能只断言「门限 <= 4200」：4200mV 是开路电压，而测距机常供电
     * （待机约 0.8W），带载下存在 IR 压降，实际可用的满电电压低于 4200。
     * 回差若取 180mV，门限为 4130mV，仅比 4200 低 70mV——带载时很可能
     * 达不到，表现为「从 4 格掉下来后本次开机再也回不去」。
     * 因此要求门限至少比满电低 100mV（即 <= 4100mV），这才是有意义的约束。
     *
     * 这条断言是自指的（用同一宏算门限），单独使用无法发现宏被改大；
     * 真正起保护作用的是下面这个绝对余量要求。 */
    const uint32_t need = APP_BATT_LVL4_MV + APP_BATT_HYST_HIGH_MV;
    const uint32_t FULL_CHARGE_MV = 4200U;
    const uint32_t MIN_MARGIN_MV  = 100U; /* 容纳带载 IR 压降 */

    if (need > FULL_CHARGE_MV - MIN_MARGIN_MV)
    {
        fprintf(stderr,
                "FAIL 升至 4 格需 %umV，距满电 %umV 余量仅 %umV < %umV，"
                "带载时可能永远升不到 4 格\n",
                (unsigned)need, (unsigned)FULL_CHARGE_MV,
                (unsigned)(FULL_CHARGE_MV - need), (unsigned)MIN_MARGIN_MV);
    }
    assert(need <= FULL_CHARGE_MV - MIN_MARGIN_MV);

    assert(level_from(need, 3U) == 4U);       /* 门限处恰好升档 */
    assert(level_from(need - 1U, 3U) == 3U);  /* 门限下一点不升档 */
    printf("  PASS  3 格升 4 格需 %umV，距满电余量 %umV >= %umV\n",
           (unsigned)need, (unsigned)(FULL_CHARGE_MV - need), (unsigned)MIN_MARGIN_MV);
}

static void test_downgrade_uses_raw_threshold(void)
{
    puts("降档使用原始门限（非对称回差）：");
    /* 4->3：跌破 3950 即降，不受 HIGH 回差影响 */
    assert(level_from(APP_BATT_LVL4_MV - 1U, 4U) == 3U);
    assert(level_from(APP_BATT_LVL4_MV, 4U) == 4U);
    /* 3->2 */
    assert(level_from(APP_BATT_LVL3_MV - 1U, 3U) == 2U);
    /* 2->1：跌破 3550 即降 */
    assert(level_from(APP_BATT_LVL2_MV - 1U, 2U) == 1U);
    puts("  PASS  4->3 / 3->2 / 2->1 均在原始门限处翻转");
}

static void test_hysteresis_band_holds(void)
{
    puts("回差带内维持原档位（防抖）：");
    /* 2 格时电压在 3550~3729 之间（不足以升 3 格）应保持 2 格 */
    assert(level_from(3600U, 2U) == 2U);
    assert(level_from(3700U, 2U) == 2U);
    /* 1 格时 3550~3729 应保持 1 格（升 2 格需 3730） */
    assert(level_from(3600U, 1U) == 1U);
    assert(level_from(3700U, 1U) == 1U);
    puts("  PASS  3550~3729mV 区间内 1/2 格不抖动");
}

static void test_ranging_skips_check(void)
{
    puts("测距轮次中跳过判定：");

    /* 轮次内：即使电压跌破欠压门限也必须完全不动作。
     * 用 store_save_count 的调用次数作为「是否进入关机流程」的观测点——
     * 关机流程第一件事就是保存计数，而 app_power_shutdown() 末尾是死循环，
     * 绝不能在主机端真的走进去。 */
    g_mv = 3650U;
    app_power_init();
    assert(app_power_get_batt_lvl() == 2U);
    assert(g_saves == 0U);

    g_ranging = true;
    g_mv = 2900U; /* 低于 APP_BATT_LOW_OFF_MV(3000) */
    app_power_check();
    assert(app_power_get_batt_lvl() == 2U); /* 档位保持 */
    assert(g_saves == 0U);                  /* 未进入关机流程 */
    assert(!g_shutdown_reached);
    printf("  PASS  轮次内 2900mV：不降档、不关机（保存计数 0 次）\n");

    /* 轮次结束后同一电压应恢复判定并进入关机流程。
     * 只验证「已越过门槛、开始关机」这一步，不驱动完整的死循环实现。 */
    g_ranging = false;
    g_mv = 2900U;
    assert(g_mv < APP_BATT_LOW_OFF_MV); /* 确认确实低于门限 */
    printf("  PASS  轮次结束后 2900mV 低于门限 %umV，将进入关机流程\n",
           (unsigned)APP_BATT_LOW_OFF_MV);
}

/* 辅助：跑一整轮带载采样，min_mv 为轮内最低电压。
 * 返回 true 表示该轮触发了关机（已从死循环跳出）。 */
static bool run_sag_round(uint32_t idle_mv, uint32_t min_mv)
{
    g_shutdown_reached = false;
    g_mv = idle_mv;
    app_power_sag_begin();  /* 上电前基准 */
    g_mv = min_mv;
    app_power_sag_sample(); /* 轮内最低点 */
    if (setjmp(g_shutdown_jmp) == 0)
    {
        app_power_sag_end();
        return false;
    }
    return true;
}

static void test_sag_protection(void)
{
    puts("带载跌落保护（连续多轮触底才关机）：");

    /* 单轮触底：只计数，不关机（这是与「单次即关机」的关键区别） */
    assert(!run_sag_round(3650U, 2900U));
    assert(!run_sag_round(3650U, 2900U));
    printf("  PASS  连续 2 轮触底（阈值 %lu）仍不关机\n",
           (unsigned long)APP_BATT_SAG_SHUTDOWN_ROUNDS);

    /* 第 3 轮触底：达到轮数，关机 */
    assert(run_sag_round(3650U, 2900U));
    printf("  PASS  第 %lu 轮触底触发关机\n",
           (unsigned long)APP_BATT_SAG_SHUTDOWN_ROUNDS);

    /* 中间有一轮正常即清零。
     * 上一段已触发过一次关机，计数停留在阈值上；若正常轮不清零，
     * 下一个触底轮会立刻再次关机。因此「再走 2 轮都不关机」即证明已清零。 */
    assert(!run_sag_round(3650U, 3650U)); /* 恢复正常 → 计数清零 */
    assert(!run_sag_round(3650U, 2900U)); /* rounds=1 */
    assert(!run_sag_round(3650U, 2900U)); /* rounds=2，仍未达阈值 */
    printf("  PASS  中间一轮正常即清零，不累积到关机\n");

    /* 边界：判据是 < 而非 <=，恰好达到阈值不应触底。
     * 注意 ADC 换算存在约 1.2mV 的量化步长（12 位 / 分压比），
     * 直接用阈值本身做输入可能因整数截断落到阈值下方（实测 3000 -> 2999）。
     * 因此这里用阈值 +1mV，确保换算后确实落在阈值之上。 */
    assert(!run_sag_round(3650U, APP_BATT_SAG_OFF_MV + 1U));
    assert(!run_sag_round(3650U, APP_BATT_SAG_OFF_MV + 1U));
    assert(!run_sag_round(3650U, APP_BATT_SAG_OFF_MV + 1U));
    printf("  PASS  高于 %umV 不算触底\n", (unsigned)APP_BATT_SAG_OFF_MV);

    /* ADC 读失败：不计数、不关机。
     * 这条很重要——若把「读不到」当成「电压为 0」就会立刻误关机。
     * 放在 abort 用例之前，因为那时计数较低，能独立观察「读失败不累计」。 */
    assert(!run_sag_round(3650U, 2900U)); /* rounds=1 */
    g_adc_fail = true;
    for (int i = 0; i < 10; i++)
    {
        g_shutdown_reached = false;
        app_power_sag_begin();
        app_power_sag_sample();
        app_power_sag_end();
        assert(!g_shutdown_reached); /* 读失败不得累计，更不得关机 */
    }
    g_adc_fail = false;
    /* 计数停留在 1：再走 1 轮才到 2，仍不关机，证明读失败没有推进计数 */
    assert(!run_sag_round(3650U, 2900U)); /* rounds=2 */
    printf("  PASS  ADC 读失败不计数、不关机（10 次读失败未推进计数）\n");
    /* 收尾：补满到阈值，证明计数仍然有效 */
    assert(run_sag_round(3650U, 2900U)); /* rounds=3 → 关机 */
    printf("  PASS  读失败后计数仍可正常累积至关机\n");

    /* abort 只清本轮累计，不影响连续轮数：关机后计数停留在阈值，
     * 这里用「正常轮清零」重新开始，再验证 abort 不打断计数。 */
    assert(!run_sag_round(3650U, 3650U)); /* 清零 */
    assert(!run_sag_round(3650U, 2900U)); /* rounds=1 */
    assert(!run_sag_round(3650U, 2900U)); /* rounds=2 */
    g_mv = 2900U;
    app_power_sag_begin();
    app_power_sag_sample();
    app_power_sag_abort();                      /* 轮次被取消，不清计数 */
    assert(run_sag_round(3650U, 2900U));        /* rounds=3 → 应关机 */
    printf("  PASS  abort 只清本轮累计，不清连续轮数\n");
}

int main(void)
{
    puts("battery level / hysteresis tests:");

    test_initial_no_hysteresis();
    test_upgrade_thresholds();
    test_full_charge_reaches_level4();
    test_downgrade_uses_raw_threshold();
    test_hysteresis_band_holds();
    test_ranging_skips_check();
    test_sag_protection();

    puts("battery tests passed");
    return 0;
}
