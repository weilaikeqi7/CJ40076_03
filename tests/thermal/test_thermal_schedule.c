/**
 * @file test_thermal_schedule.c
 * @brief 低温验证加热排程测试
 *
 * 验证两件事：
 *   1. 时间窗口边界准确（0/10/55/75/115/135 分钟六个翻转点）；
 *   2. 窗口内原有的温度闭环与电压保护未被破坏。
 *
 * 编译时须定义 -DENABLE_HEATER_SCHEDULE=1。
 */
#include "app_thermal.h"
#include "bsp_adc.h"

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

/* ---------------------- 被测模块依赖的桩 ---------------------- */

static uint16_t g_duty;     /* 当前下发的占空比（千分比） */
static int16_t  g_temp_c10; /* NTC 温度（0.1℃） */
static bool     g_ranging;  /* 是否处于测距轮次 */

int16_t bsp_ntc_temperature_c10(void) { return g_temp_c10; }
void    dev_heater_init(void) { g_duty = 0U; }
void    dev_heater_set_power(uint16_t permille) { g_duty = permille; }
void    dev_heater_off(void) { g_duty = 0U; }
bool    measure_round_active(void) { return g_ranging; }

/* ---------------------- 测试用常量 ---------------------- */

#define COLD_C10  (-400) /* -40.0℃：极寒区，闭环会选 COLD_HIGH */
#define WARM_C10  (200)  /* +20.0℃：高于停止门限 15.5℃ */
#define VBAT_FULL 3700U  /* 高于 RICH(3500) 门限：极寒走 40% 档 */
#define VBAT_LOW  3000U  /* 低于 SAFE(3150) 门限：触发电压切断 */

#define DUTY_COLD_HIGH 400U
#define DUTY_OFF       0U

/* ---------------------- 用例 1：窗口边界 ---------------------- */

static void test_schedule_boundaries(void)
{
    /* 期望的占空比翻转点（自开机起的分钟数） */
    static const struct
    {
        unsigned min;
        uint16_t duty;
    } expect[] = {
        {  0U, DUTY_COLD_HIGH}, /* 开机即加热 */
        { 10U, DUTY_OFF},       /* 第 1 段停止 */
        { 55U, DUTY_COLD_HIGH}, /* 第 2 段加热（覆盖 1h 检查点） */
        { 75U, DUTY_OFF},       /* 第 2 段停止 */
        {115U, DUTY_COLD_HIGH}, /* 第 3 段加热（覆盖 2h 检查点） */
        {135U, DUTY_OFF},       /* 之后永久停止 */
    };
    const unsigned expect_n = (unsigned)(sizeof(expect) / sizeof(expect[0]));
    unsigned idx = 0U;
    uint16_t prev;
    uint32_t sec;

    g_temp_c10 = COLD_C10;
    g_ranging  = false;
    app_thermal_init();

    prev = g_duty;
    for (sec = 0U; sec <= (140U * 60U); sec++)
    {
        app_thermal_step(VBAT_FULL);
        if (g_duty != prev)
        {
            assert(idx < expect_n);
            assert((sec / 60U) == expect[idx].min); /* 翻转时刻 */
            assert(g_duty == expect[idx].duty);     /* 翻转后的档位 */
            printf("  PASS  %3umin -> duty=%u\n", expect[idx].min, (unsigned)g_duty);
            idx++;
            prev = g_duty;
        }
    }

    assert(idx == expect_n); /* 翻转点数量必须完全一致 */
}

/* ---------------------- 用例 2：窗口内保留温度闭环 ---------------------- */

static void test_window_keeps_temp_loop(void)
{
    g_temp_c10 = WARM_C10;
    g_ranging  = false;
    app_thermal_init();

    /* 第 1 秒处于加热窗口内，但温度已高于停止门限，必须不加热 */
    app_thermal_step(VBAT_FULL);
    assert(g_duty == DUTY_OFF);
    printf("  PASS  warm temp inside window -> duty=0\n");
}

/* ---------------------- 用例 3：窗口内保留电压保护 ---------------------- */

static void test_window_keeps_volt_cut(void)
{
    g_temp_c10 = COLD_C10;
    g_ranging  = false;
    app_thermal_init();

    /* 第 1 秒处于加热窗口内，但电压低于自保门限，必须切断 */
    app_thermal_step(VBAT_LOW);
    assert(g_duty == DUTY_OFF);
    printf("  PASS  low vbat inside window -> duty=0\n");
}

/* ---------------------- 用例 4：窗口外不加热 ---------------------- */

static void test_outside_window_off(void)
{
    uint32_t sec;

    g_temp_c10 = COLD_C10;
    g_ranging  = false;
    app_thermal_init();

    /* 走到第 20 分钟（落在第 1 段停止期内），即使极寒也必须为 0 */
    for (sec = 0U; sec < (20U * 60U); sec++)
    {
        app_thermal_step(VBAT_FULL);
    }
    assert(g_duty == DUTY_OFF);
    printf("  PASS  outside window -> duty=0\n");
}

int main(void)
{
    puts("heater schedule tests:");

    test_schedule_boundaries();
    test_window_keeps_temp_loop();
    test_window_keeps_volt_cut();
    test_outside_window_off();

    puts("thermal schedule tests passed");
    return 0;
}
