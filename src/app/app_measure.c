/**
 * @file app_measure.c
 * @brief 传感器任务独占测距状态机；按键任务仅提交请求。
 */
#include "app_measure.h"
#include "app_attitude.h"
#include "app_config.h"
#include "app_power.h"
#include "dev_ranger.h"
#include "FreeRTOS.h"
#include "task.h"

#define LOG_TAG "MEAS"
#define LOG_MOD_ID LOG_MOD_MEAS
#include "rtt_log.h"

#include <string.h>

typedef enum
{
    ST_IDLE = 0,
    ST_POWER_UP, /* 测距机上电，等待启动完成（非阻塞计时） */
    ST_SETUP,
    ST_COMMAND_WAIT,
    ST_ROUND,
    ST_SESSION_WAIT,
} meas_state_t;

/* 只有固定大小的请求/快照记录跨任务共享，访问时使用短临界区。
 * 邮箱合并尚未处理的按键请求，同时保留连续模式连续按键的启停奇偶性。 */
static meas_mode_t requested_mode = MEAS_MODE_SINGLE;
static bool requested_running;
static bool clear_requested;
static uint32_t request_generation;
static measure_result_t result;
static measure_result_t published_result;
static bool published_flag;
static bool active_snapshot;
static uint32_t round_id_snapshot;

/* 以下轮次工作状态由调用 measure_poll 的传感器任务独占。 */
static meas_state_t state;
static meas_mode_t mode;
static uint32_t generation;
static uint32_t next_round_id;
static measure_result_t working;
static uint32_t round_start_tick;
static uint32_t last_frame_tick;
static uint32_t next_round_tick;
static bool any_frame;
static bool oor_received;
static uint16_t frame_count;
static uint8_t max_target_no;
static const char* publish_reason = "unknown";

static void round_begin(void)
{
    memset(&working, 0, sizeof(working));
    any_frame = false;
    oor_received = false;
    frame_count = 0U;
    max_target_no = 0U;
    /* 带载跌落保护：此刻测距机尚未上电，本次采样即本轮空闲基准 */
    app_power_sag_begin();
    /* 测距机按轮次上下电：先上电，等启动完成后再发指令。
     * TFC-03D 上电启动 ≤300ms，期间不接受指令。 */
    ranger_power_up_start();
    state = ST_POWER_UP;
    taskENTER_CRITICAL();
    if (generation == request_generation)
    {
        result = working;
        active_snapshot = true;
    }
    taskEXIT_CRITICAL();
}

/** 轮次收尾统一断电，覆盖正常结束、超时、取消三条路径。 */
static void round_power_down(void)
{
    ranger_power_ctl(false);
}

static void round_publish(void)
{
    working.publish_tick = xTaskGetTickCount();
    round_power_down(); /* 一轮结束即断电，含连续/测试的轮间 */
    /* 结算本轮带载跌落：连续多轮触底则关机保护电池与测距机。
     * 放在断电之后：此时负载已撤销，不影响已累计的最低值。 */
    app_power_sag_end();
    state = ST_IDLE;
    if (mode == MEAS_MODE_CONT || mode == MEAS_MODE_TEST)
    {
        state = ST_SESSION_WAIT;
        next_round_tick = round_start_tick + pdMS_TO_TICKS(
            mode == MEAS_MODE_CONT ? APP_MEASURE_CONT_PERIOD_MS : APP_MEASURE_TEST_PERIOD_MS);
    }

    /* 解析期间到达的停止/切模式/重触发请求使旧轮次失效。
     * 临界区仅提交固定大小快照，不执行串口、日志、等待或结果计算。 */
    taskENTER_CRITICAL();
    if (generation == request_generation)
    {
        result = working;
        published_result = working;
        published_flag = true;
        active_snapshot = false;
        requested_running = state != ST_IDLE;
    }
    taskEXIT_CRITICAL();

#if ENABLE_DEBUG_LOG
    /* 轮次结果（临界区外打印）：结束原因/帧数/近远目标/耗时 */
    {
        char dgn[LOG_MM_BUF_SIZE];
        char dgf[LOG_MM_BUF_SIZE];
        LOGI("round %lu done: %s frames=%u n=%s f=%s t=%lums",
             (unsigned long)working.round_id, publish_reason, (unsigned)frame_count,
             log_mm(dgn, sizeof(dgn), working.near_mm, working.near_valid ? 1 : 0),
             log_mm(dgf, sizeof(dgf), working.far_mm, working.far_valid ? 1 : 0),
             (unsigned long)(working.publish_tick - working.start_tick));
    }
#endif
}

static void round_finalize(void)
{
    if ((frame_count <= 1U && max_target_no == 0U) ||
        (working.far_valid && working.near_valid && working.far_mm == working.near_mm))
    {
        working.far_valid = false;
    }
    round_publish();
}

static void round_aggregate_frame(const ranger_range_t* fr)
{
    uint32_t dist_mm;
    uint8_t st_low = fr->status & 0x0FU;
    if (st_low == 0x04U || fr->distance_m < 0.0f)
    {
        oor_received = true;
        return;
    }
    dist_mm = (uint32_t)(fr->distance_m * 1000.0f + 0.5f);
    if (frame_count != UINT16_MAX)
    {
        frame_count++;
    }
    any_frame = true;
    last_frame_tick = fr->tick;
    if (fr->target_no > max_target_no)
    {
        max_target_no = fr->target_no;
    }
    if (!working.near_valid || dist_mm < working.near_mm)
    {
        working.near_valid = true;
        working.near_mm = dist_mm;
    }
    if (st_low == 0x02U || st_low == 0x03U || fr->target_no > 0U)
    {
        if (!working.far_valid || dist_mm > working.far_mm)
        {
            working.far_valid = true;
            working.far_mm = dist_mm;
        }
    }
}

void measure_set_mode(meas_mode_t new_mode)
{
    if ((unsigned int)new_mode > (unsigned int)MEAS_MODE_TEST)
    {
        return;
    }
    taskENTER_CRITICAL();
    requested_mode = new_mode;
    requested_running = false;
    clear_requested = true;
    request_generation++;
    taskEXIT_CRITICAL();
    LOGD("req: set mode=%u", (unsigned)new_mode);
}

void measure_stop(void)
{
    taskENTER_CRITICAL();
    requested_running = false;
    clear_requested = true;
    request_generation++;
    taskEXIT_CRITICAL();
    LOGI("req: stop");
}

void measure_trigger(void)
{
    taskENTER_CRITICAL();
    if (requested_mode == MEAS_MODE_CONT || requested_mode == MEAS_MODE_TEST)
    {
        requested_running = !requested_running;
    }
    else
    {
        requested_running = true;
    }
    if (requested_running)
    {
        active_snapshot = true;
    }
    request_generation++;
    taskEXIT_CRITICAL();
    LOGI("req: trigger run=%d", requested_running ? 1 : 0);
}

void measure_poll(void)
{
    ranger_range_t fr;
    uint32_t now;
    uint32_t requested_generation;
    bool run;
    bool clear;

    taskENTER_CRITICAL();
    requested_generation = request_generation;
    run = requested_running;
    clear = clear_requested;
    clear_requested = false;
    mode = requested_mode;
    if (generation != requested_generation)
    {
        active_snapshot = run;
    }
    if (clear)
    {
        memset(&result, 0, sizeof(result));
        memset(&published_result, 0, sizeof(published_result));
        published_flag = false;
    }
    else if (generation != requested_generation && !run)
    {
        /* 连续/测试会话按键停止时保留上一笔已完成结果；
         * 即使被取消的新轮次已经清空显示槽，也恢复上一笔结果。 */
        result = published_result;
    }
    taskEXIT_CRITICAL();
    if (generation != requested_generation)
    {
        /* 进入本分支有两种情形，必须区分，否则会把「新轮次启动」误判成
         * 「轮次被取消」：
         *   a) 确有一轮在进行中被丢弃（停止/切模式/重触发）→ 该轮数据
         *      不完整，必须 abort，不计入带载跌落的连续轮数；
         *   b) 本来就没有活动轮次，只是请求代号变了（例如 reset 后首次
         *      触发）→ 无需 abort，否则会平白重置本轮累计。
         * 判据是进入前的 state：只有非 ST_IDLE 才说明真有轮次被丢弃。
         * 注意 run 为真时下面会重新 round_begin()，此时 abort 正好把
         * 旧轮次的残留累计清掉，两件事不冲突。 */
        bool had_active_round = (state != ST_IDLE);

        generation = requested_generation;
        state = ST_IDLE;
        ranger_discard_ranges();
        round_power_down(); /* 取消/切模式/停止都要断电，避免测距机悬空常开 */
        if (had_active_round)
        {
            app_power_sag_abort();
        }
        if (run)
        {
            round_begin();
        }
    }

    ranger_poll();
    while (ranger_get_range(&fr))
    {
        if (state == ST_ROUND && !fr.continuous)
        {
            round_aggregate_frame(&fr);
        }
    }

    /* 发送前检查解析期间抢占到达的请求，避免继续推进已取消轮次。 */
    taskENTER_CRITICAL();
    run = generation == request_generation;
    taskEXIT_CRITICAL();
    if (!run)
    {
        return;
    }

    /* 带载跌落采样：覆盖轮次全程的三段负载（上电冲击/通信/出光）。
     * 必须位于各状态分支的 return 之前，否则会漏掉 ST_POWER_UP 的
     * 400ms 启动冲击——本分支最大的负载，也是常供电版本没有的。
     * 取消路径不结算（见下方），因为被截断的轮次数据不完整。 */
    if (state == ST_POWER_UP || state == ST_SETUP ||
        state == ST_COMMAND_WAIT || state == ST_ROUND)
    {
        app_power_sag_sample();
    }

    now = xTaskGetTickCount();
    if (state == ST_SESSION_WAIT && (int32_t)(now - next_round_tick) >= 0)
    {
        round_begin();
    }
    if (state == ST_POWER_UP)
    {
        /* 非阻塞等待测距机启动完成。此处绝不可用 vTaskDelay：
         * 本函数由传感器任务调用，阻塞会同时冻住姿态与 GNSS 的更新。 */
        if (!ranger_power_up_ready())
        {
            return;
        }
        state = ST_SETUP;
    }
    if (state == ST_SETUP)
    {
        /* 仅发送固定长度串口指令时暂停任务调度，关闭检查到发送之间的
         * 按键抢占窗口；中断保持开启，20ms 指令间隔绝不暂停调度等待。 */
        vTaskSuspendAll();
        if (generation == request_generation &&
            ranger_try_set_target_mode(RANGER_TARGET_MULTI))
        {
            state = ST_COMMAND_WAIT;
        }
        else
        {
        }
        (void)xTaskResumeAll();
        if (state != ST_COMMAND_WAIT)
        {
            LOGW("ranger set multi-target cmd not sent (busy/cancelled)");
        }
        return;
    }
    if (state == ST_COMMAND_WAIT)
    {
        /* 姿态同样由传感器任务更新，在实际尝试发送 SINGLE 的边界取快照，
         * 不使用按键时刻或轮次活动标志的上升沿，保证重触发也重新取样。 */
        bool valid;
        int32_t heading;
        int32_t pitch;
        vTaskSuspendAll();
        valid = attitude_valid();
        heading = attitude_heading_c01();
        pitch = attitude_pitch_c01();
        if (generation == request_generation && ranger_try_range_single())
        {
            round_start_tick = xTaskGetTickCount();
            last_frame_tick = round_start_tick;
            next_round_id++;
            if (next_round_id == 0U)
            {
                next_round_id++;
            }
            working.round_id = next_round_id;
            working.request_id = generation;
            working.start_tick = round_start_tick;
            working.mode = mode;
            working.attitude_valid = valid;
            working.heading_c01 = heading;
            working.pitch_c01 = pitch;
            state = ST_ROUND;
            taskENTER_CRITICAL();
            round_id_snapshot = next_round_id;
            taskEXIT_CRITICAL();
        }
        (void)xTaskResumeAll();
        if (state == ST_ROUND)
        {
            LOGD("single cmd sent, round=%lu att=%d", (unsigned long)next_round_id,
                 working.attitude_valid ? 1 : 0);
        }
        else
        {
            LOGD("single cmd not sent (tx gap/cancelled)");
        }
        return;
    }
    if (state != ST_ROUND)
    {
        return;
    }
    if (oor_received || (any_frame &&
        (now - last_frame_tick) >= pdMS_TO_TICKS(APP_MEASURE_SILENCE_MS)))
    {
        publish_reason = oor_received ? "out_of_range" : "silence";
        round_finalize();
    }
    else if ((now - round_start_tick) >= pdMS_TO_TICKS(APP_MEASURE_TIMEOUT_MS))
    {
        working.near_valid = false;
        working.far_valid = false;
        publish_reason = "timeout";
        round_publish();
    }
}

bool measure_is_running(void)
{
    bool running;
    taskENTER_CRITICAL();
    running = requested_running;
    taskEXIT_CRITICAL();
    return running;
}

bool measure_round_active(void)
{
    bool active;
    taskENTER_CRITICAL();
    active = active_snapshot;
    taskEXIT_CRITICAL();
    return active;
}

uint32_t measure_round_id(void)
{
    uint32_t id;
    taskENTER_CRITICAL();
    id = round_id_snapshot;
    taskEXIT_CRITICAL();
    return id;
}

const measure_result_t* measure_get_result(void)
{
    return &result;
}

void measure_copy_result(measure_result_t* out)
{
    taskENTER_CRITICAL();
    *out = result;
    taskEXIT_CRITICAL();
}

bool measure_take_result(measure_result_t* out)
{
    bool fresh;
    taskENTER_CRITICAL();
    fresh = published_flag;
    if (fresh)
    {
        *out = published_result;
        published_flag = false;
    }
    taskEXIT_CRITICAL();
    return fresh;
}

bool measure_result_is_current(const measure_result_t* snapshot)
{
    bool current;
    taskENTER_CRITICAL();
    current = snapshot->round_id != 0U && snapshot->request_id == request_generation;
    taskEXIT_CRITICAL();
    return current;
}

bool measure_take_published(void)
{
    bool fresh;
    taskENTER_CRITICAL();
    fresh = published_flag;
    published_flag = false;
    taskEXIT_CRITICAL();
    return fresh;
}
