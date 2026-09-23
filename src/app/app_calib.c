/**
 * @file app_calib.c
 * @brief 三型号硬件校准与主控补偿状态机。
 */
#include "app_calib.h"

#include "app_attitude.h"
#include "app_config.h"
#include "dev_compass.h"

#define LOG_TAG "CALB"
#define LOG_MOD_ID LOG_MOD_CALIB
#include "rtt_log.h"

/* 异步硬件命令：由 calib_step() 在按键任务中逐步推进。 */
typedef enum
{
    CMD_NONE = 0,
    CMD_MAG_START,
    CMD_MAG_END,
    CMD_MAG_SAMPLE,
    CMD_ACCEL,
    CMD_ANGLE_REF,
    CMD_FACTORY,
} calib_command_t;

static calib_state_t state = CALIB_NONE;
static calib_command_t pending;
static bool async_started;
/* 磁场结束命令已发起但尚未完成，期间保持 CALIB_MAG。 */
static bool mag_finishing;
static app_offsets_t work;

static bool hardware_busy(void)
{
    return state == CALIB_ACC_BUSY || state == CALIB_ANG_BUSY ||
           state == CALIB_FACTORY_BUSY;
}

static int16_t* page_ptr(void)
{
    switch (state)
    {
    case CALIB_PIT: return &work.pit_c01;
    case CALIB_HIT: return &work.hit_c01;
    case CALIB_HER: return &work.her_c01;
    default: return &work.her_c01;
    }
}

static int16_t page_max(void)
{
    return state == CALIB_PIT ? APP_PIT_MAX_C01 : APP_HIT_MAX_C01;
}

#if ENABLE_DEBUG_LOG
/** 校准状态名（日志用） */
static const char* calib_state_name(calib_state_t s)
{
    switch (s)
    {
    case CALIB_PIT:         return "PIt";
    case CALIB_HIT:         return "HIt";
    case CALIB_HER:         return "HEr";
    case CALIB_MAG:         return "MAG";
    case CALIB_ACC_BUSY:    return "ACC";
    case CALIB_ANG_BUSY:    return "ANG";
    case CALIB_FACTORY_BUSY: return "FACTORY";
    default:                return "NONE";
    }
}
#endif /* ENABLE_DEBUG_LOG */

static void page_enter(calib_state_t page)
{
    attitude_get_offsets(&work);
    state = page;
    app_key_set_calib_mode(true);
    LOGI("enter %s page (cur pit=%d hit=%d her=%d)", calib_state_name(page),
         (int)work.pit_c01, (int)work.hit_c01, (int)work.her_c01);
}

static void page_exit(void)
{
    LOGI("exit %s page -> save", calib_state_name(state));
    (void)store_save_offsets(&work);
    state = CALIB_NONE;
    app_key_set_calib_mode(false);
}

static void page_adjust(int16_t delta_c01)
{
    int16_t* value = page_ptr();
    int32_t next = (int32_t)*value + delta_c01;
    int16_t limit = page_max();

    if (next > limit) next = limit;
    if (next < -limit) next = -limit;
    *value = (int16_t)next;
    attitude_set_offsets(&work);
    LOGD("%s adjust %+d -> %d", calib_state_name(state), (int)delta_c01, (int)*value);
}

bool calib_handle_key(const app_key_event_t* evt)
{
    /* 关机由应用层优先处理；此处只消费校准相关按键。
       入口多击（4~10击）即使在 setup 中也允许入队，由 calib_step 里重试机制等待 busy 结束。 */
    if (pending != CMD_NONE || hardware_busy()) return true;
    if (state != CALIB_NONE && compass_is_busy()) return true;

    if (state == CALIB_NONE)
    {
        if ((evt->evt & APP_KEY_EVT_MODE_CLICKS) == 0U) return false;

        switch (evt->arg)
        {
        case 4U:
            page_enter(CALIB_HER);
            return true;
        case 5U:
            state = CALIB_MAG;
            mag_finishing = false;
            pending = CMD_MAG_START;
            LOGI("mag cal start req");
            return true;
        case 6U:
            return true;
        case 7U:
            page_enter(CALIB_PIT);
            return true;
        case 8U:
            if (!compass_mag_uses_samples())
            {
                state = CALIB_ACC_BUSY;
                pending = CMD_ACCEL;
                LOGI("accel cal req");
            }
            return true;
        case 9U:
            if (!compass_mag_uses_samples())
            {
                state = CALIB_ANG_BUSY;
                pending = CMD_ANGLE_REF;
                LOGI("angle ref req");
            }
            return true;
        case 10U:
            state = CALIB_FACTORY_BUSY;
            pending = CMD_FACTORY;
            LOGI("factory reset req");
            return true;
        default:
            return false;
        }
    }

    if (state == CALIB_MAG)
    {
        compass_cal_state_t cal;
        compass_get_cal_state_snapshot(&cal);
        if ((evt->evt & APP_KEY_EVT_MODE_CLICKS) != 0U && evt->arg == 6U)
        {
            pending = CMD_MAG_END;
            LOGI("mag cal end req");
        }
        else if ((evt->evt & APP_KEY_EVT_POWER_SHORT) != 0U &&
                 compass_mag_uses_samples() && !cal.score_valid)
        {
            pending = CMD_MAG_SAMPLE;
            LOGD("mag sample req (%u/%u)", (unsigned)cal.sample_count,
                 (unsigned)APP_MAG_CAL_TOTAL_SAMPLES);
        }
        return true;
    }

    if ((evt->evt & APP_KEY_EVT_BOTH_LONG) != 0U)
    {
        if (state == CALIB_PIT)
        {
            state = CALIB_HIT;
            LOGI("page PIt -> HIt");
        }
        else
        {
            page_exit();
        }
        return true;
    }

    if ((evt->evt & (APP_KEY_EVT_POWER_SHORT | APP_KEY_EVT_POWER_REPEAT)) != 0U)
    {
        page_adjust(10);
        return true;
    }
    if ((evt->evt & (APP_KEY_EVT_MODE_SINGLE | APP_KEY_EVT_MODE_REPEAT)) != 0U)
    {
        page_adjust(-10);
        return true;
    }
    return true;
}

void calib_step(void)
{
    calib_command_t command;
    compass_cal_state_t cal;

    compass_step();
    if (compass_is_busy()) return;

    /* 磁场校准过程跟踪：采样点进度 + 评分出现（测试判定校准质量的核心数据） */
    if (state == CALIB_MAG)
    {
        static bool    s_score_logged;
        static uint8_t s_last_samples = 0xFFU;
        compass_get_cal_state_snapshot(&cal);
        if (cal.sample_count != s_last_samples)
        {
            s_last_samples = cal.sample_count;
            LOGI("mag sample %u/%u", (unsigned)cal.sample_count,
                 (unsigned)APP_MAG_CAL_TOTAL_SAMPLES);
        }
        if (cal.score_valid && !s_score_logged)
        {
            s_score_logged = true;
            LOGI("mag cal DONE: score=%.3f", (double)cal.cal_score);
        }
        else if (!cal.score_valid)
        {
            s_score_logged = false;
        }
    }

    /* 结束请求保持在磁场校准状态，直到设备停止/保存序列全部执行完毕。 */
    if (mag_finishing)
    {
        mag_finishing = false;
        state = CALIB_NONE;
        LOGI("mag cal sequence finished");
        return;
    }

    /* 应用层应先停止测距并完成上电；这里仅执行一小步，不能阻塞任务。 */
    command = pending;
    pending = CMD_NONE;
    switch (command)
    {
    case CMD_MAG_START:
        /* 若罗盘还在发 setup 序列（busy），保留请求等下一拍重试，避免启动命令被静默丢弃 */
        if (compass_is_busy())
        {
            pending = CMD_MAG_START;
            break;
        }
        compass_calib_mag_start();
        break;
    case CMD_MAG_END:
        compass_calib_mag_end();
        mag_finishing = compass_is_busy();
        if (!mag_finishing)
        {
            state = CALIB_NONE;
        }
        break;
    case CMD_MAG_SAMPLE:
        /* 罗盘忙时保留采样请求，等下一拍重试，防止按键采样被静默丢弃 */
        if (compass_is_busy())
        {
            pending = CMD_MAG_SAMPLE;
            break;
        }
        compass_get_cal_state_snapshot(&cal);
        if (!cal.score_valid) compass_calib_take_sample();
        break;
    case CMD_ACCEL:
        async_started = compass_calib_accel();
        break;
    case CMD_ANGLE_REF:
        async_started = compass_calib_angle_ref();
        break;
    case CMD_FACTORY:
        async_started = compass_factory_reset();
        break;
    default:
        break;
    }

    if (!hardware_busy() || compass_is_busy()) return;
    if (async_started)
    {
        if (state == CALIB_FACTORY_BUSY)
        {
            work.pit_c01 = APP_DEFAULT_PIT_C01;
            work.hit_c01 = APP_DEFAULT_HIT_C01;
            work.her_c01 = APP_DEFAULT_HER_C01;
            (void)store_save_offsets(&work);
            attitude_set_offsets(&work);
            LOGI("factory reset done, offsets restored to defaults");
        }
    }
    else
    {
        LOGW("calib cmd not started (busy or unsupported on %s)", compass_model_name());
    }
    async_started = false;
    state = CALIB_NONE;
}

calib_state_t calib_get_state(void) { return state; }

int16_t calib_page_value_c01(void)
{
    return (state >= CALIB_PIT && state <= CALIB_HER) ? *page_ptr() : 0;
}

bool calib_mag_in_progress(void) { return state == CALIB_MAG; }

bool calib_page_active(void) { return state != CALIB_NONE; }
