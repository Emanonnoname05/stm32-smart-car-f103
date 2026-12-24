#include "avoid.h"
#include "motor.h"
#include "track.h"

typedef enum {
    AV_STAGE_STOP = 0,
    AV_STAGE_TURN_OUT,
    AV_STAGE_FWD_OUT,
    AV_STAGE_TURN_BACK,
    AV_STAGE_SEARCH_LINE
} avoid_stage_t;

typedef enum {
    UT_STAGE_BLIND = 0,
    UT_STAGE_SEARCH
} uturn_stage_t;

static avoid_stage_t s_av_stage = AV_STAGE_STOP;
static uint32_t s_av_stage_start = 0U;

static uturn_stage_t s_ut_stage = UT_STAGE_BLIND;
static uint32_t s_ut_stage_start = 0U;

static void turn_out(int8_t speed)
{
#if (AVOID_BYPASS_RIGHT == 1)
    /* 向右原地转 */
    Motor_SetLeft(speed);
    Motor_SetRight((int8_t)(-speed));
#else
    /* 向左原地转 */
    Motor_SetLeft((int8_t)(-speed));
    Motor_SetRight(speed);
#endif
}

static void turn_back(int8_t speed)
{
#if (AVOID_BYPASS_RIGHT == 1)
    /* 向左原地转对回黑线 */
    Motor_SetLeft((int8_t)(-speed));
    Motor_SetRight(speed);
#else
    /* 向右原地转对回黑线 */
    Motor_SetLeft(speed);
    Motor_SetRight((int8_t)(-speed));
#endif
}

static void arc_search_line(void)
{
#if (AVOID_BYPASS_RIGHT == 1)
    /* 左弧慢行切回黑线 */
    Motor_SetLeft(AVOID_SEARCH_SLOW);
    Motor_SetRight(AVOID_SEARCH_FAST);
#else
    /* 右弧慢行切回黑线 */
    Motor_SetLeft(AVOID_SEARCH_FAST);
    Motor_SetRight(AVOID_SEARCH_SLOW);
#endif
}

void Avoid_Start(uint32_t now_ms)
{
    s_av_stage = AV_STAGE_STOP;
    s_av_stage_start = now_ms;
    Car_Stop();
}

avoid_result_t Avoid_Step(uint32_t now_ms, uint8_t track_data)
{
    uint32_t elapsed = (uint32_t)(now_ms - s_av_stage_start);

    switch (s_av_stage)
    {
        case AV_STAGE_STOP:
            Car_Stop();
            if (elapsed >= AVOID_STOP_MS) {
                s_av_stage = AV_STAGE_TURN_OUT;
                s_av_stage_start = now_ms;
            }
            break;

        case AV_STAGE_TURN_OUT:
            turn_out(AVOID_TURN_SPEED);
            if (elapsed >= AVOID_TURN_OUT_MS) {
                s_av_stage = AV_STAGE_FWD_OUT;
                s_av_stage_start = now_ms;
            }
            break;

        case AV_STAGE_FWD_OUT:
            Motor_SetLeft(AVOID_FWD_SPEED);
            Motor_SetRight(AVOID_FWD_SPEED);
            if (elapsed >= AVOID_FORWARD_OUT_MS) {
                s_av_stage = AV_STAGE_TURN_BACK;
                s_av_stage_start = now_ms;
            }
            break;

        case AV_STAGE_TURN_BACK:
            turn_back(AVOID_TURN_SPEED);
            if (elapsed >= AVOID_TURN_BACK_MS) {
                s_av_stage = AV_STAGE_SEARCH_LINE;
                s_av_stage_start = now_ms;
            }
            break;

        case AV_STAGE_SEARCH_LINE:
            arc_search_line();
            if (elapsed >= AVOID_SEARCH_MIN_MS && track_data != 0U) {
                /* 绕障切回黑线，设定转向记忆方向并平滑交回自动循迹 */
#if (AVOID_BYPASS_RIGHT == 1)
                Track_SetLastDir(-1);
#else
                Track_SetLastDir(1);
#endif
                Track_ResetLostTimer();
                return AVOID_DONE_ON_LINE;
            }
            if (elapsed >= AVOID_SEARCH_MAX_MS) {
                Car_Stop();
                return AVOID_TIMEOUT_LOST;
            }
            break;

        default:
            Car_Stop();
            return AVOID_TIMEOUT_LOST;
    }

    return AVOID_RUNNING;
}

void UTurn_Start(uint32_t now_ms)
{
    s_ut_stage = UT_STAGE_BLIND;
    s_ut_stage_start = now_ms;
}

avoid_result_t UTurn_Step(uint32_t now_ms, uint8_t track_data)
{
    uint32_t elapsed = (uint32_t)(now_ms - s_ut_stage_start);
    int8_t turn_spd = UTURN_TURN_SPEED;

    /* 掉头软启动：前 180ms 从 45% 线性升至 65%，消除瞬间大电流拉垮 5V 导致蓝牙重启断联 */
    if (s_ut_stage == UT_STAGE_BLIND && elapsed < UTURN_RAMP_MS) {
        int32_t ramp = (int32_t)UTURN_START_SPEED +
                       (((int32_t)(UTURN_TURN_SPEED - UTURN_START_SPEED) * (int32_t)elapsed) / (int32_t)UTURN_RAMP_MS);
        turn_spd = (int8_t)ramp;
    }

    /* 原地左转实现 180° 掉头（正转一圈 -> 掉头反转一圈） */
    Motor_SetLeft((int8_t)(-turn_spd));
    Motor_SetRight(turn_spd);

    if (s_ut_stage == UT_STAGE_BLIND) {
        if (elapsed >= UTURN_BLIND_MS) {
            s_ut_stage = UT_STAGE_SEARCH;
            s_ut_stage_start = now_ms;
        }
        return AVOID_RUNNING;
    }

    /* 优先对齐中间探头，任意探头压线亦可平滑恢复循迹 */
    if ((track_data & 0x02U) != 0U || track_data != 0U) {
        Track_SetLastDir(-1);
        Track_ResetLostTimer();
        return AVOID_DONE_ON_LINE;
    }

    if (elapsed >= UTURN_SEARCH_MAX_MS) {
        Car_Stop();
        return AVOID_TIMEOUT_LOST;
    }

    return AVOID_RUNNING;
}
