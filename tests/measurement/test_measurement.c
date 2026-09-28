/* 使用真实测量状态机和测距协议解析器，模拟串口与任务抢占。
 * 验证请求取消、发送边界姿态快照、发布一致性、目标聚合及计时回绕。
 *
 * 测距机改为按轮次上下电后，每轮在发指令前多出一段启动等待
 * （RANGER_POWER_UP_MS）。本文件中所有「轮次内事件」的时刻都相对
 * start() 之后整体后移 BOOT_MS；未加 BOOT_MS 的时刻即上电等待期内，
 * 用于断言此时不得发指令、也不得断电。 */
#include "app_measure.h"
#include "app_config.h"
#include "dev_ranger.h"
#include "bsp_uart.h"
#include "task.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint32_t tick;
static unsigned critical_depth, suspended, delays, tx_count;
static bool ranger_pwr;
static uint8_t tx_cmd[256];
static uint32_t tx_tick[256];
static uint8_t rx[4096];
static size_t rx_head, rx_tail;
static bool att_valid = true;
static int32_t heading = 1234, pitch = -456;
static void (*read_hook)(void);
static void (*suspend_hook)(void);

void test_enter_critical(void) { critical_depth++; }
void test_exit_critical(void) { assert(critical_depth); critical_depth--; }
uint32_t xTaskGetTickCount(void) { return tick; }
void vTaskDelay(uint32_t ticks)
{
    assert(!critical_depth && !suspended);
    delays++;
    tick += ticks;
}
void vTaskSuspendAll(void)
{
    /* 模拟高优先级按键任务在暂停调度前抢占，请求代号复查必须阻止
     * 已取消轮次继续发送指令。 */
    if (suspend_hook)
    {
        void (*hook)(void) = suspend_hook;
        suspend_hook = NULL;
        hook();
    }
    suspended++;
}
int xTaskResumeAll(void) { assert(suspended); suspended--; return 0; }
bool attitude_valid(void) { return att_valid; }
int32_t attitude_heading_c01(void) { return heading; }
int32_t attitude_pitch_c01(void) { return pitch; }
void bsp_pwr_ranger(bool on) { ranger_pwr = on; }

/* 带载跌落保护的桩：本套件只验证测距状态机，不涉及电池判定。
 * 计数调用次数以便断言「轮次开始/结束/取消都正确通知了电源模块」。 */
static unsigned sag_begin_calls, sag_sample_calls, sag_end_calls, sag_abort_calls;
void app_power_sag_begin(void) { ++sag_begin_calls; }
void app_power_sag_sample(void) { ++sag_sample_calls; }
void app_power_sag_end(void) { ++sag_end_calls; }
void app_power_sag_abort(void) { ++sag_abort_calls; }
void bsp_uart_init(bsp_uart_t port, uint32_t baud)
{
    assert(port == BSP_UART_RANGER && baud == 115200U);
}
void bsp_uart_flush_rx(bsp_uart_t port)
{
    assert(port == BSP_UART_RANGER);
    rx_head = rx_tail = 0U;
}
void bsp_uart_write(bsp_uart_t port, const void* bytes, size_t n)
{
    const uint8_t* p = bytes;
    uint8_t sum = 0U;
    assert(port == BSP_UART_RANGER && !critical_depth);
    assert(n >= 6U && n <= 10U && p[0] == 0xEE && p[1] == 0x16);
    for (size_t i = 3U; i < n - 1U; i++) sum = (uint8_t)(sum + p[i]);
    assert(sum == p[n - 1U]);
    /* 串口发送必须在上电且启动等待结束之后 */
    assert(ranger_pwr && ranger_power_up_ready());
    if (tx_count) assert((uint32_t)(tick - tx_tick[tx_count - 1U]) >= 20U);
    assert(tx_count < sizeof(tx_cmd));
    tx_cmd[tx_count] = p[4];
    tx_tick[tx_count++] = tick;
}
size_t bsp_uart_read(bsp_uart_t port, void* out, size_t n)
{
    assert(port == BSP_UART_RANGER && n == 1U && !critical_depth);
    if (read_hook)
    {
        void (*hook)(void) = read_hook;
        read_hook = NULL;
        hook();
    }
    if (rx_tail == rx_head) return 0U;
    *(uint8_t*)out = rx[rx_tail++];
    return 1U;
}

/* 上电启动等待：轮次启动到可下发指令之间的固定延时 */
#define BOOT_MS RANGER_POWER_UP_MS

static void append_range(uint8_t status, uint16_t meters)
{
    uint8_t frame[] = {0xEE, 0x16, 6, 3, 2, status,
        (uint8_t)(meters >> 8), (uint8_t)meters, 0, 0};
    for (size_t i = 3U; i < sizeof(frame) - 1U; i++)
        frame[9] = (uint8_t)(frame[9] + frame[i]);
    assert(rx_head + sizeof(frame) < sizeof(rx));
    memcpy(rx + rx_head, frame, sizeof(frame));
    rx_head += sizeof(frame);
}
static void poll_at(uint32_t when)
{
    unsigned before = delays;
    tick = when;
    measure_poll();
    assert(delays == before && !critical_depth && !suspended);
}
static void reset(meas_mode_t mode, uint32_t when)
{
    measure_set_mode(mode);
    poll_at(when);
    ranger_init();
    ranger_power_ctl(false); /* 强制已知断电状态，避免用例间相互影响 */
    delays = 0U;
    tx_count = 0U;
    tick = when;
    att_valid = true;
    heading = 1234;
    pitch = -456;
    sag_begin_calls = sag_sample_calls = sag_end_calls = sag_abort_calls = 0U;
    assert(!ranger_pwr && !measure_is_running() && !measure_round_active());
}

/* 触发一轮并推进到 cmd2（单次测距）已发出。返回轮次编号。
 * 返回时 tick = when + BOOT_MS + 20。 */
static uint32_t start(uint32_t when)
{
    unsigned before = tx_count;
    measure_trigger();
    assert(measure_is_running() && measure_round_active());
    assert(tx_count == before); /* 按键请求不直接操作串口。 */

    /* 上电等待期内不得发指令，但必须已上电 */
    poll_at(when);
    assert(tx_count == before && ranger_pwr);
    poll_at(when + BOOT_MS - 1U);
    assert(tx_count == before && ranger_pwr);

    /* 计时满才发出多目标设置（cmd 3） */
    poll_at(when + BOOT_MS);
    assert(tx_count == before + 1U && tx_cmd[before] == 3U);

    /* 指令间隔届满才发出单次测距（cmd 2） */
    poll_at(when + BOOT_MS + 19U);
    assert(tx_count == before + 1U);
    poll_at(when + BOOT_MS + 20U);
    assert(tx_count == before + 2U && tx_cmd[before + 1U] == 2U);
    return measure_round_id();
}

static measure_result_t finish(uint32_t when, uint16_t meters)
{
    measure_result_t result;
    append_range(0U, meters);
    poll_at(when);
    poll_at(when + APP_MEASURE_SILENCE_MS - 1U);
    assert(!measure_take_result(&result));
    poll_at(when + APP_MEASURE_SILENCE_MS);
    assert(measure_take_result(&result));
    assert(!measure_take_result(&result));
    assert(result.near_valid && result.near_mm == (uint32_t)meters * 1000U);
    return result;
}

static void test_gap_stop_and_mode(void)
{
    reset(MEAS_MODE_SINGLE, 0U);

    /* tick 为零也必须走完启动等待，且期间保持供电 */
    measure_trigger();
    poll_at(0U);
    assert(tx_count == 0U && ranger_pwr);
    poll_at(BOOT_MS - 1U);
    assert(tx_count == 0U && ranger_pwr);

    poll_at(BOOT_MS);
    assert(tx_count == 1U);
    measure_stop();
    assert(measure_round_active()); /* 传感器轮询后才确认停止。 */
    poll_at(BOOT_MS + 20U);
    assert(tx_count == 1U && !measure_round_active());
    assert(!ranger_pwr); /* 被取消的轮次必须断电 */
    poll_at(4000U);
    assert(!measure_take_published());

    measure_trigger();
    poll_at(5000U);
    assert(ranger_pwr); /* 新一轮重新上电 */
    measure_set_mode(MEAS_MODE_TEST);
    poll_at(5000U + BOOT_MS);
    assert(tx_count == 1U && !measure_is_running() && !ranger_pwr);
    measure_trigger();
    measure_trigger(); /* 传感器处理前两次快速按键仍等价于启停一次。 */
    poll_at(5040U);
    assert(tx_count == 1U && !measure_is_running());
}

static void test_attitude_and_restart(void)
{
    reset(MEAS_MODE_MULTI, 100U);
    uint32_t old_id = start(100U);

    measure_trigger(); /* 测量中重触发，不产生活动标志上升沿。 */
    heading = 5000;
    poll_at(140U);
    assert(ranger_pwr); /* 重触发后重新上电等待 */
    heading = 6789;
    pitch = -123;
    poll_at(140U + BOOT_MS);      /* 新轮次 cmd3 */
    poll_at(140U + BOOT_MS + 20U); /* 新轮次 cmd2 */
    uint32_t new_id = measure_round_id();
    assert(new_id != old_id);
    heading = 20000;
    pitch = 4000;
    measure_result_t result = finish(150U + BOOT_MS + 20U, 100U);
    assert(result.round_id == new_id && result.start_tick == 140U + BOOT_MS + 20U);
    assert(result.mode == MEAS_MODE_MULTI && result.attitude_valid);
    assert(result.heading_c01 == 6789 && result.pitch_c01 == -123);
    assert(!result.far_valid && measure_result_is_current(&result));
    measure_set_mode(MEAS_MODE_SINGLE);
    assert(!measure_result_is_current(&result));
    poll_at(400U);
    measure_copy_result(&result);
    assert(!result.near_valid && !result.far_valid);

    reset(MEAS_MODE_MULTI, 500U);
    att_valid = false;
    start(500U);
    att_valid = true;
    result = finish(530U + BOOT_MS, 120U);
    assert(!result.attitude_valid); /* 禁止回退到稍后的有效姿态。 */
    assert(!ranger_pwr);            /* 发布后断电 */
}

static void test_preemption_and_stale_input(void)
{
    reset(MEAS_MODE_SINGLE, 1000U);
    measure_trigger();
    poll_at(1000U);
    assert(tx_count == 0U && ranger_pwr); /* 上电等待中，尚未发指令 */
    poll_at(1000U + BOOT_MS);
    assert(tx_count == 1U);
    suspend_hook = measure_stop;
    poll_at(1000U + BOOT_MS + 20U);
    assert(tx_count == 1U); /* final check closes check->send race */
    poll_at(1000U + BOOT_MS + 30U);
    assert(!measure_round_active() && !ranger_pwr);

    start(1100U);
    append_range(0, 999U);
    read_hook = measure_stop; /* stop while ranger drain/aggregation runs */
    poll_at(1130U + BOOT_MS);
    poll_at(1400U + BOOT_MS);
    assert(!measure_take_published());

    /* 断电状态下 ranger_poll 必须完全不读串口：此时测距机 TX 高阻，
     * 悬空引脚的噪声不得进入解析器。 */
    assert(!ranger_pwr);
    rx_head = rx_tail = 0U;
    append_range(0, 888U);
    rx_head -= 4U; /* 故意留半帧 */
    ranger_poll();
    assert(rx_tail == 0U); /* 一个字节都没被消费，说明轮询确实空转 */

    /* 重新上电后，上电清缓存必须把这段残留半帧彻底丢弃 */
    start(1500U);
    assert(rx_head == 0U && rx_tail == 0U);
    measure_result_t result = finish(1530U + BOOT_MS, 42U);
    assert(result.near_mm == 42000U);

    /* Buffered old complete frame in the setup gap is discarded. */
    measure_trigger();
    poll_at(1800U);
    poll_at(1800U + BOOT_MS);
    append_range(0, 777U);
    poll_at(1800U + BOOT_MS + 20U);
    result = finish(1830U + BOOT_MS + 20U, 43U);
    assert(result.near_mm == 43000U);
}

static void test_aggregation_and_timeout(void)
{
    reset(MEAS_MODE_SINGLE, 2000U);
    start(2000U);
    for (unsigned i = 0U; i < 16U; i++) append_range((uint8_t)(i << 4), (uint16_t)(10U + i));
    poll_at(2030U + BOOT_MS);
    poll_at(2230U + BOOT_MS);
    measure_result_t result;
    assert(measure_take_result(&result));
    assert(result.near_mm == 10000U && result.far_valid && result.far_mm == 25000U);
    assert(!measure_is_running() && !ranger_pwr);

    start(2300U);
    append_range(0x03U, 20U);
    append_range(0x13U, 20U);
    poll_at(2330U + BOOT_MS);
    poll_at(2530U + BOOT_MS);
    assert(measure_take_result(&result) && !result.far_valid);

    start(2600U);
    append_range(4U, UINT16_MAX);
    poll_at(2630U + BOOT_MS);
    assert(measure_take_result(&result) && !result.near_valid && !result.far_valid);

    start(2700U);
    poll_at(2720U + BOOT_MS + APP_MEASURE_TIMEOUT_MS - 1U);
    assert(!measure_take_result(&result));
    poll_at(2720U + BOOT_MS + APP_MEASURE_TIMEOUT_MS);
    assert(measure_take_result(&result) && !result.near_valid);
    assert(!ranger_pwr); /* 超时收尾同样断电 */
}

static void test_periods_and_stop_retains_result(void)
{
    for (unsigned test = 0; test < 2U; test++)
    {
        meas_mode_t mode = test ? MEAS_MODE_TEST : MEAS_MODE_CONT;
        uint32_t period = test ? APP_MEASURE_TEST_PERIOD_MS : APP_MEASURE_CONT_PERIOD_MS;
        /* cmd2 时刻即 round_start_tick，轮间周期自它起算 */
        uint32_t t1 = 10000U + BOOT_MS + 20U;

        reset(mode, 10000U);
        uint32_t first_id = start(10000U);
        measure_result_t result = finish(10030U + BOOT_MS, 15U);
        assert(result.mode == mode && measure_is_running() && !measure_round_active());
        assert(!ranger_pwr); /* 轮间断电：省电的关键 */

        /* 轮间到点：先上电，等启动完成才发指令 */
        poll_at(t1 + period - 1U);
        assert(tx_count == 2U && !ranger_pwr);
        poll_at(t1 + period);
        assert(tx_count == 2U && ranger_pwr && measure_round_active());
        poll_at(t1 + period + BOOT_MS);
        assert(tx_count == 3U); /* cmd3 */
        poll_at(t1 + period + BOOT_MS + 20U);
        assert(tx_count == 4U && measure_round_id() != first_id);

        result = finish(t1 + period + BOOT_MS + 30U, 25U);
        /* Cancel the following round while waiting for its SINGLE command.
         * 第 3 轮起点 = 第 2 轮 round_start_tick + period
         *            = (t1 + period + BOOT_MS + 20) + period。 */
        uint32_t r3_begin = t1 + 2U * period + BOOT_MS + 20U;
        poll_at(r3_begin);
        assert(measure_round_active() && ranger_pwr);
        unsigned commands_before_stop = tx_count;
        measure_trigger(); /* session toggle stop retains last result */
        poll_at(r3_begin + 1U);
        assert(tx_count == commands_before_stop && !ranger_pwr);
        measure_copy_result(&result);
        assert(!measure_is_running() && result.near_valid && result.near_mm == 25000U);
        measure_stop(); /* explicit stop clears last result */
        poll_at(t1 + 3U * period);
        measure_copy_result(&result);
        assert(!result.near_valid);
    }
}

static void test_tick_wrap(void)
{
    /* 启动等待跨越 tick 回绕：cmd2 时刻回绕后的值即 start_tick */
    uint32_t when = UINT32_MAX - 10U;
    uint32_t cmd2_at = when + BOOT_MS + 20U;

    reset(MEAS_MODE_SINGLE, when);
    start(when);
    measure_result_t result = finish(cmd2_at + 11U, 33U);
    assert(result.near_mm == 33000U && result.start_tick == cmd2_at);
}

/* 带载跌落保护的生命周期挂钩：轮次开始/结束/取消必须正确通知电源模块。
 * 若挂钩漏接，凹陷数据会跨轮残留或整轮漏采，导致该保护失效或误关机。 */
static void test_sag_hooks(void)
{
    /* --- 正常一轮：begin 一次、end 一次、abort 不出现 --- */
    reset(MEAS_MODE_SINGLE, 100U);
    assert(sag_begin_calls == 0U);
    uint32_t id = start(100U);
    assert(id != 0U && sag_begin_calls == 1U);
    /* 采样必须从 ST_POWER_UP 就开始，覆盖 400ms 启动冲击；
     * start() 已推进到 cmd2，跨越了 POWER_UP/SETUP/COMMAND_WAIT 三个状态，
     * 因此采样次数应显著大于 1。 */
    assert(sag_sample_calls > 1U);

    measure_result_t r = finish(130U + BOOT_MS, 50U);
    assert(r.near_mm == 50000U);
    assert(sag_end_calls == 1U && sag_abort_calls == 0U);

    /* --- 轮次被取消：必须 abort，且不得 end（数据不完整不参与连续计数）--- */
    reset(MEAS_MODE_SINGLE, 10000U);
    measure_trigger();
    poll_at(10000U);
    assert(sag_begin_calls == 1U);
    measure_stop();               /* 请求取消 */
    poll_at(10000U + BOOT_MS + 20U); /* 传感器任务确认取消 */
    assert(!measure_round_active());
    assert(sag_abort_calls == 1U && sag_end_calls == 0U);

    printf("  PASS  sag hooks: begin/end/abort 挂接正确，采样覆盖上电阶段\n");

    /* --- 超时收尾也必须 end（走 round_publish 路径）--- */
    reset(MEAS_MODE_SINGLE, 20000U);
    start(20000U);
    uint32_t t0 = 20000U + BOOT_MS + 20U;
    poll_at(t0 + APP_MEASURE_TIMEOUT_MS - 1U);
    assert(sag_end_calls == 0U);
    poll_at(t0 + APP_MEASURE_TIMEOUT_MS);
    assert(sag_end_calls == 1U);
    printf("  PASS  超时轮同样结算（end 调用 1 次）\n");
}

int main(void)
{
    test_gap_stop_and_mode();
    test_attitude_and_restart();
    test_preemption_and_stale_input();
    test_aggregation_and_timeout();
    test_periods_and_stop_retains_result();
    test_tick_wrap();
    test_sag_hooks();
    puts("measurement tests passed");
    return 0;
}
