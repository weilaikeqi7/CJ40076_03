/**
 * @file test_thermal_prewarm.c
 * @brief 冷启动自热（10% 小电流预热）状态机测试
 *
 * 覆盖的语义：
 *   1. 第一拍即为 10%，不再先按 COLD_LOW 打满 20%；
 *   2. 自热恰好持续 APP_HEATER_PREWARM_SEC 秒，之后升到 COLD_LOW；
 *   3. 状态持续期间不得重复自热（旧的无限循环隐患）；
 *   4. "极寒 + 电压偏低"的每一种重新进入方式都要重新自热：
 *        电压回升到 >=RICH 后再跌回 / 跌破 SAFE 被切断后回升 / 温度升出极寒区后再降回；
 *   5. 电压充裕时不自热，直接走 COLD_HIGH。
 *
 * 历史背景：旧实现把重置块放在函数末尾，并用温度滞环共用的 s_last_duty == 0 当
 * 边沿判据。极寒区档位恒非零，该条件除上电第一拍外永不成立，自热实际每次上电只
 * 触发一次，注释所称"下次掉压时可用"从未成立；同时重置在末尾执行导致第一秒先打
 * 20%。本测试同时锁住这两点。
 */
#include "app_config.h"
#include "app_thermal.h"
#include "bsp_adc.h"

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

/* ---------------------- 被测模块依赖的桩 ---------------------- */

static uint16_t g_duty;
static int16_t  g_temp_c10;
static bool     g_ranging;

int16_t bsp_ntc_temperature_c10(void) { return g_temp_c10; }
void    dev_heater_init(void) { g_duty = 0U; }
void    dev_heater_set_power(uint16_t permille) { g_duty = permille; }
void    dev_heater_off(void) { g_duty = 0U; }
bool    measure_round_active(void) { return g_ranging; }

/* ---------------------- 测试用常量 ---------------------- */

#define COLD_C10    (-400) /* -40.0℃：极寒区 */
#define WARM_C10    (200)  /* +20.0℃：高于停止门限 15.5℃，加热关闭 */
#define VBAT_RICH   3600U  /* >= RICH(3500)：电压充裕 */
#define VBAT_MID    3400U  /* < RICH(3500)，>= SAFE(3150)：偏低但未被切断 */
#define VBAT_CUT    3000U  /* < SAFE(3150)：触发电压切断 */
#define VBAT_RESUME 3350U  /* >= RESUME(3300) 且 < RICH：切断后刚恢复 */

#define DUTY_PREWARM   100U
#define DUTY_COLD_LOW  200U
#define DUTY_COLD_HIGH 400U
#define DUTY_OFF       0U

#define PREWARM_SEC APP_HEATER_PREWARM_SEC

/** 连续走 n 拍，每拍都要求占空比等于 expect */
static void expect_duty(uint32_t vbat, uint16_t expect, unsigned n, const char* what)
{
    unsigned i;

    for (i = 0U; i < n; i++)
    {
        app_thermal_step(vbat);
        assert(g_duty == expect);
    }
    printf("  PASS  %s -> duty=%u x%u\n", what, (unsigned)expect, n);
}

/** 把自热跑完（自热结束后落在 COLD_LOW） */
static void drain_prewarm(uint32_t vbat)
{
    expect_duty(vbat, DUTY_PREWARM, PREWARM_SEC, "prewarm");
    expect_duty(vbat, DUTY_COLD_LOW, 1U, "prewarm done");
}

/* ---------------------- 用例 1：冷启动起点与时长 ---------------------- */

static void test_cold_boot_timing(void)
{
    g_temp_c10 = COLD_C10;
    g_ranging  = false;
    app_thermal_init();

    /* 第 0 拍就必须是 10%：旧实现在这里给的是 COLD_LOW(200) */
    app_thermal_step(VBAT_MID);
    assert(g_duty == DUTY_PREWARM);
    printf("  PASS  cold boot first step is prewarm, not COLD_LOW\n");

    /* 合计恰好 PREWARM_SEC 拍自热（上面已占 1 拍） */
    expect_duty(VBAT_MID, DUTY_PREWARM, PREWARM_SEC - 1U, "prewarm rest");
    expect_duty(VBAT_MID, DUTY_COLD_LOW, 1U, "step up after prewarm");
}

/* ---------------------- 用例 2：状态持续不得重复自热 ---------------------- */

static void test_no_repeat_while_state_holds(void)
{
    unsigned i;

    g_temp_c10 = COLD_C10;
    g_ranging  = false;
    app_thermal_init();
    drain_prewarm(VBAT_MID);

    /* 条件一直成立，自热不得再次触发（否则退化为永久 10%） */
    for (i = 0U; i < 60U; i++)
    {
        app_thermal_step(VBAT_MID);
        assert(g_duty == DUTY_COLD_LOW);
    }
    printf("  PASS  sustained cold+low holds COLD_LOW, no re-prewarm\n");
}

/* ---------------------- 用例 3：电压回升后跌回 ---------------------- */

static void test_rearm_after_voltage_recovers(void)
{
    g_temp_c10 = COLD_C10;
    g_ranging  = false;
    app_thermal_init();
    drain_prewarm(VBAT_MID);

    /* 电压充裕：直接高档，且离开"电压偏低"状态 */
    expect_duty(VBAT_RICH, DUTY_COLD_HIGH, 3U, "vbat rich");

    /* 电压跌回偏低：必须重新自热，这正是"下次掉压时可用" */
    drain_prewarm(VBAT_MID);
    printf("  PASS  re-arm after vbat sag\n");
}

/* ---------------------- 用例 4：电压切断后恢复 ---------------------- */

static void test_rearm_after_voltage_cut(void)
{
    g_temp_c10 = COLD_C10;
    g_ranging  = false;
    app_thermal_init();
    drain_prewarm(VBAT_MID);

    /* 跌破 SAFE：切断 */
    expect_duty(VBAT_CUT, DUTY_OFF, 3U, "vbat cut");

    /* 回升到 RESUME 之上但仍是"偏低"：滞环止住打嗝后，自热让电池缓过来 */
    drain_prewarm(VBAT_RESUME);
    printf("  PASS  re-arm after voltage cut recovery\n");
}

/* ---------------------- 用例 5：温度离开极寒区后回到极寒区 ---------------------- */

static void test_rearm_after_temperature_cycle(void)
{
    g_temp_c10 = COLD_C10;
    g_ranging  = false;
    app_thermal_init();
    drain_prewarm(VBAT_MID);

    /* 升到室温：加热关闭，离开极寒区 */
    g_temp_c10 = WARM_C10;
    expect_duty(VBAT_MID, DUTY_OFF, 3U, "warm");

    /* 降回极寒区：重新自热 */
    g_temp_c10 = COLD_C10;
    drain_prewarm(VBAT_MID);
    printf("  PASS  re-arm after temperature cycle\n");
}

/* ---------------------- 用例 6：电压充裕时不走自热 ---------------------- */

static void test_no_prewarm_when_rich(void)
{
    g_temp_c10 = COLD_C10;
    g_ranging  = false;
    app_thermal_init();

    /* 自始至终电压充裕：不得插入 10% 自热段 */
    expect_duty(VBAT_RICH, DUTY_COLD_HIGH, PREWARM_SEC + 5U, "rich from boot");
    printf("  PASS  rich vbat skips prewarm entirely\n");
}

/* ---------------------- 用例 7：测距期间不受自热计时影响 ---------------------- */

static void test_ranging_still_forces_prewarm_duty(void)
{
    g_temp_c10 = COLD_C10;
    g_ranging  = false;
    app_thermal_init();
    drain_prewarm(VBAT_MID);

    /* 测距轮次中强制最低档；此时不得消耗也不得重置自热计时 */
    g_ranging = true;
    expect_duty(VBAT_MID, DUTY_PREWARM, 5U, "ranging");

    /* 轮次结束后回到闭环档位，且不因测距期间"离开过"而重新自热 */
    g_ranging = false;
    expect_duty(VBAT_MID, DUTY_COLD_LOW, 5U, "after ranging");
    printf("  PASS  ranging does not re-trigger prewarm\n");
}

int main(void)
{
    puts("heater prewarm tests:");

    test_cold_boot_timing();
    test_no_repeat_while_state_holds();
    test_rearm_after_voltage_recovers();
    test_rearm_after_voltage_cut();
    test_rearm_after_temperature_cycle();
    test_no_prewarm_when_rich();
    test_ranging_still_forces_prewarm_duty();

    puts("thermal prewarm tests passed");
    return 0;
}
