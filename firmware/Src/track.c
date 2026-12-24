#include "track.h"
#include "main.h"
#include "motor.h"

/*
 * 双层方向记忆 + 渐进差速 + PWM 斜坡平滑：
 *   s_ever_seen_line: 是否已压过黑线（防止刚上电放白桌上就自己跑）
 *   s_last_dir:       上一次有效状态的方向 (-1=偏左, 0=居中直行, +1=偏右)
 *   s_last_turn_dir:  上一次非零弯道方向 (-1=左, +1=右)，直行 010 时不清零
 *   s_hold_dir:       当前侧探头持续压线方向 (-1/0/+1)
 *   s_turn_hold_ms:   同向侧探头累计压线时长 (ms)，短触轻修、持续压线才升级急转
 *   s_cur_l / s_cur_r:当前经斜坡平滑后的左右轮输出速度 (%)
 */
static uint8_t s_ever_seen_line = 0U;
static int8_t s_last_dir = 0;
static int8_t s_last_turn_dir = 0;
static int8_t s_hold_dir = 0;
static uint32_t s_turn_hold_ms = 0U;
static uint32_t s_lost_start_ms = 0U;
static uint32_t s_last_step_ms = 0U;
static uint8_t s_in_lost = 0U;
static int8_t s_cur_l = 0;
static int8_t s_cur_r = 0;

void Track_Init(void)
{
    s_ever_seen_line = 0U;
    s_last_dir = 0;
    s_last_turn_dir = 0;
    s_hold_dir = 0;
    s_turn_hold_ms = 0U;
    s_lost_start_ms = 0U;
    s_last_step_ms = HAL_GetTick();
    s_in_lost = 0U;
    s_cur_l = 0;
    s_cur_r = 0;
}

void Track_SetLastDir(int8_t dir)
{
    s_ever_seen_line = 1U;
    if (dir < 0) {
        s_last_dir = -1;
        s_last_turn_dir = -1;
    } else if (dir > 0) {
        s_last_dir = 1;
        s_last_turn_dir = 1;
    } else {
        s_last_dir = 0;
    }
}

void Track_ResetLostTimer(void)
{
    s_in_lost = 0U;
    s_lost_start_ms = HAL_GetTick();
    s_hold_dir = 0;
    s_turn_hold_ms = 0U;
    s_last_step_ms = HAL_GetTick();
    s_cur_l = 0;
    s_cur_r = 0;
}

/*
 * 硬件引脚（对齐底板原理图 ZR_Anduio_EVK.SchDoc）：
 *   track_L (左探头) -> PA4 (bit2, 权重 4)
 *   track_M (中探头) -> PA5 (bit1, 权重 2)
 *   track_R (右探头) -> PB1 (bit0, 权重 1)
 */
uint8_t Track_ReadState(void)
{
    uint8_t l = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4) == TRACK_BLACK_LEVEL) ? 1U : 0U;
    uint8_t m = (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5) == TRACK_BLACK_LEVEL) ? 1U : 0U;
    uint8_t r = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_1) == TRACK_BLACK_LEVEL) ? 1U : 0U;
#if (TRACK_SWAP_LR == 1)
    uint8_t tmp = l;
    l = r;
    r = tmp;
#endif
    return (uint8_t)((l << 2) | (m << 1) | r);
}

static int8_t slew_toward(int8_t cur, int8_t target, int8_t step)
{
    int16_t diff = (int16_t)target - (int16_t)cur;
    if (diff > step) {
        return (int8_t)(cur + step);
    }
    if (diff < -step) {
        return (int8_t)(cur - step);
    }
    return target;
}

static void apply_smooth_drive(int8_t target_l, int8_t target_r)
{
    s_cur_l = slew_toward(s_cur_l, target_l, TRACK_PWM_SLEW_STEP);
    s_cur_r = slew_toward(s_cur_r, target_r, TRACK_PWM_SLEW_STEP);
    Motor_SetLeft(s_cur_l);
    Motor_SetRight(s_cur_r);
}

static void stop_immediate(void)
{
    s_cur_l = 0;
    s_cur_r = 0;
    s_hold_dir = 0;
    s_turn_hold_ms = 0U;
    Car_Stop();
}

static void assign_dir_pair(int8_t dir, int8_t outer_spd, int8_t inner_spd,
                            int8_t *out_l, int8_t *out_r)
{
    if (dir < 0) {
        *out_l = inner_spd;
        *out_r = outer_spd;
    } else if (dir > 0) {
        *out_l = outer_spd;
        *out_r = inner_spd;
    } else {
        *out_l = 0;
        *out_r = 0;
    }
}

/* 侧探头持续压线渐进差速：短触轻修、中段渐变、久压急弯轴转 */
static void compute_side_turn(int8_t dir, uint32_t hold_ms,
                              int8_t *out_l, int8_t *out_r)
{
    int8_t outer_spd;
    int8_t inner_spd;

    if (hold_ms <= TRACK_HOLD_GENTLE_MS) {
        outer_spd = TRACK_SPEED_GENTLE_OUT;
        inner_spd = TRACK_SPEED_GENTLE_IN;
    } else if (hold_ms <= TRACK_HOLD_SHARP_MS) {
        uint32_t span = TRACK_HOLD_SHARP_MS - TRACK_HOLD_GENTLE_MS;
        uint32_t el = hold_ms - TRACK_HOLD_GENTLE_MS;
        int32_t inner = (int32_t)TRACK_SPEED_GENTLE_IN -
                        (((int32_t)(TRACK_SPEED_GENTLE_IN - TRACK_SPEED_MID_IN) * (int32_t)el) / (int32_t)span);
        outer_spd = TRACK_SPEED_MID_OUT;
        inner_spd = (int8_t)inner;
    } else {
        outer_spd = TRACK_SPEED_SHARP_OUT;
        inner_spd = TRACK_SPEED_SHARP_IN;
    }

    assign_dir_pair(dir, outer_spd, inner_spd, out_l, out_r);
}

/* 弯道进入盲区后的渐进找线：前 180ms 保持前进差速，避免立刻反转画龙 */
static void compute_lost_turn(int8_t dir, uint32_t phase_ms,
                              int8_t *out_l, int8_t *out_r)
{
    if (phase_ms < TRACK_TURN_GAP_GRACE_MS) {
        assign_dir_pair(dir, 62, 42, out_l, out_r);
    } else if (phase_ms < TRACK_TURN_PIVOT_END_MS) {
        assign_dir_pair(dir, 64, 0, out_l, out_r);
    } else {
        assign_dir_pair(dir, TRACK_SPEED_SEARCH_OUT, TRACK_SPEED_SEARCH_IN, out_l, out_r);
    }
}

/*
 * 0~7 八状态丝滑渐进差速循迹（100 Hz 采样控制 + 盲区穿越 + 斜坡平滑）：
 *  000(0): 盲区过渡/丢线 -> 直行进入前 650ms 稳速直行穿越，弯道进入渐进找线，真丢线 3.5s 停车
 *  001(1): 右侧探头黑线 -> 短触轻修，持续压线平滑升级至右急弯轴转
 *  010(2): 中间黑线，稳速直行
 *  011(3): 右小弯，柔和差速右转
 *  100(4): 左侧探头黑线 -> 短触轻修，持续压线平滑升级至左急弯轴转
 *  101(5): 十字路口，低速直行通过
 *  110(6): 左小弯，柔和差速左转
 *  111(7): 全黑十字路口，低速直行通过
 */
void Track_ControlStep(uint8_t state)
{
#if (TRACK_DEBUG_ONLY == 1)
    (void)state;
    stop_immediate();
    return;
#else
    uint32_t now = HAL_GetTick();
    uint32_t dt = (uint32_t)(now - s_last_step_ms);
    if (dt > 50U) {
        dt = 50U;
    }
    s_last_step_ms = now;

    uint8_t st = state & 0x07U;
    int8_t target_l = 0;
    int8_t target_r = 0;

    if (st != 0U) {
        s_ever_seen_line = 1U;
        s_in_lost = 0U;
    }

    switch (st)
    {
        case 0U: /* 000: 全白（细黑线滑入探头盲区 or 真丢线） */
#if (TRACK_LOST_ACTION_SEARCH == 1)
            if (!s_ever_seen_line) {
                stop_immediate();
                return;
            }
            if (!s_in_lost) {
                s_in_lost = 1U;
                s_lost_start_ms = now;
            }
            uint32_t lost_ms = (uint32_t)(now - s_lost_start_ms);
            if (lost_ms >= TRACK_LOST_STOP_MS) {
                stop_immediate();
                return;
            } else if (s_last_dir == 0) {
                /* 从直行进入盲区：前 650ms 与直行等速平滑穿过盲区 */
                if (lost_ms < TRACK_GAP_STRAIGHT_MS) {
                    target_l = TRACK_SPEED_GAP_FWD;
                    target_r = TRACK_SPEED_GAP_FWD;
                } else {
                    compute_lost_turn(s_last_turn_dir,
                                      lost_ms - TRACK_GAP_STRAIGHT_MS,
                                      &target_l, &target_r);
                }
            } else {
                /* 从弯道偏离进入盲区：先温和前进差速，再渐进升至轴转与寻线 */
                compute_lost_turn(s_last_dir, lost_ms, &target_l, &target_r);
            }
            if (target_l == 0 && target_r == 0) {
                stop_immediate();
                return;
            }
            apply_smooth_drive(target_l, target_r);
#else
            stop_immediate();
#endif
            break;

        case 1U: /* 001: 右侧探头压线（短触轻修 -> 持续压线渐进加重） */
            s_last_dir = 1;
            s_last_turn_dir = 1;
            if (s_hold_dir == 1) {
                s_turn_hold_ms += dt;
            } else {
                s_hold_dir = 1;
                s_turn_hold_ms = 0U;
            }
            compute_side_turn(1, s_turn_hold_ms, &target_l, &target_r);
            apply_smooth_drive(target_l, target_r);
            break;

        case 2U: /* 010: 直行（保留 s_last_turn_dir 供超长盲区兜底） */
            s_last_dir = 0;
            s_hold_dir = 0;
            s_turn_hold_ms = 0U;
            apply_smooth_drive(TRACK_SPEED_STRAIGHT, TRACK_SPEED_STRAIGHT);
            break;

        case 3U: /* 011: 右小弯，双轮柔和差速 */
            s_last_dir = 1;
            s_last_turn_dir = 1;
            s_hold_dir = 1;
            s_turn_hold_ms = 0U;
            apply_smooth_drive(TRACK_SPEED_SMALL_OUT, TRACK_SPEED_SMALL_IN);
            break;

        case 4U: /* 100: 左侧探头压线（短触轻修 -> 持续压线渐进加重） */
            s_last_dir = -1;
            s_last_turn_dir = -1;
            if (s_hold_dir == -1) {
                s_turn_hold_ms += dt;
            } else {
                s_hold_dir = -1;
                s_turn_hold_ms = 0U;
            }
            compute_side_turn(-1, s_turn_hold_ms, &target_l, &target_r);
            apply_smooth_drive(target_l, target_r);
            break;

        case 5U: /* 101: 十字路口，低速直行 */
            s_last_dir = 0;
            s_hold_dir = 0;
            s_turn_hold_ms = 0U;
            apply_smooth_drive(TRACK_SPEED_CROSS, TRACK_SPEED_CROSS);
            break;

        case 6U: /* 110: 左小弯，双轮柔和差速 */
            s_last_dir = -1;
            s_last_turn_dir = -1;
            s_hold_dir = -1;
            s_turn_hold_ms = 0U;
            apply_smooth_drive(TRACK_SPEED_SMALL_IN, TRACK_SPEED_SMALL_OUT);
            break;

        case 7U: /* 111: 全黑十字路口，低速直行 */
            s_last_dir = 0;
            s_hold_dir = 0;
            s_turn_hold_ms = 0U;
            apply_smooth_drive(TRACK_SPEED_CROSS, TRACK_SPEED_CROSS);
            break;

        default:
            stop_immediate();
            break;
    }
#endif
}
