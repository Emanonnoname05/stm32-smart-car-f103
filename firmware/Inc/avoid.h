#ifndef AVOID_H
#define AVOID_H

#include <stdint.h>

/* ===================== 现场场地微调参数区 ===================== */
#define AVOID_TRIGGER_MM      220      /* 触发避障距离阈值：220 mm = 22 cm */
#define AVOID_DEBOUNCE_COUNT  2U       /* 连续 2 次有效近距才触发，防误检 */
#define AVOID_BYPASS_RIGHT    1        /* 1 = 向右绕开再左切回线；0 = 向左绕开再右切回线 */

/* 5 阶段绕障时间 (ms) — 根据场地摩擦力、电池电量微调 */
#define AVOID_STOP_MS         250U     /* 阶段1：发现障碍后短停稳车 */
#define AVOID_TURN_OUT_MS     470U     /* 阶段2：原地转离黑线 */
#define AVOID_FORWARD_OUT_MS  620U     /* 阶段3：斜前直行越过障碍物 */
#define AVOID_TURN_BACK_MS    560U     /* 阶段4：反向转向对回赛道方向 */
#define AVOID_SEARCH_MIN_MS   250U     /* 阶段5：盲走最短时间，避免误切原位置 */
#define AVOID_SEARCH_MAX_MS   3800U    /* 阶段5：找线最长超时，超时安全停车 */

/* 绕障动作速度 (PWM 0~100) */
#define AVOID_TURN_SPEED      62
#define AVOID_FWD_SPEED       60
#define AVOID_SEARCH_FAST     62
#define AVOID_SEARCH_SLOW     36

/* 一键原地 180° 掉头寻线参数（用于正转一圈切反转一圈） */
#define UTURN_BLIND_MS        520U     /* 先盲转离开当前黑线（匹配 65% 柔和转速） */
#define UTURN_SEARCH_MAX_MS   4000U    /* 继续转向找反向黑线的最长超时（防误超时停机） */
#define UTURN_TURN_SPEED      65       /* 柔和稳速掉头，降低峰值电流防蓝牙掉电断联 */
#define UTURN_START_SPEED     45       /* 掉头软启动初速 (%) */
#define UTURN_RAMP_MS         180U     /* 掉头软启动斜坡时长 (ms) */
/* ============================================================ */

typedef enum {
    AVOID_RUNNING = 0,
    AVOID_DONE_ON_LINE = 1,
    AVOID_TIMEOUT_LOST = 2
} avoid_result_t;

void Avoid_Start(uint32_t now_ms);
avoid_result_t Avoid_Step(uint32_t now_ms, uint8_t track_data);

void UTurn_Start(uint32_t now_ms);
avoid_result_t UTurn_Step(uint32_t now_ms, uint8_t track_data);

#endif /* AVOID_H */
