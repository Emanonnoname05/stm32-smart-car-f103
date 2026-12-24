#ifndef TRACK_H
#define TRACK_H

#include <stdint.h>

/* 检测到黑线时的有效电平：默认高电平 (GPIO_PIN_SET)；若模块反相请改为 GPIO_PIN_RESET */
#define TRACK_BLACK_LEVEL         GPIO_PIN_SET

/* 如果左右红外探头排线插反（遇左黑却往右打），把 0 改为 1 即可软件互换 */
#define TRACK_SWAP_LR             0

/* 全白 (000) 丢线处理：0 = 立即停车；1 = 盲区惯性穿越 + 方向记忆找线（默认 1） */
#define TRACK_LOST_ACTION_SEARCH  1

/* 从直行滑入“探头间距盲区”时，持续稳速直行穿越的最长时间 (ms) */
#define TRACK_GAP_STRAIGHT_MS     650U

/* 侧探头脱离回到盲区后的渐进过渡时间 (ms) */
#define TRACK_TURN_GAP_GRACE_MS   180U   /* 前 180ms 维持温和前进差速，绝不立刻反转 */
#define TRACK_TURN_PIVOT_END_MS   520U   /* 180~520ms 升至平滑轴转，超时再原地寻线 */

/* 侧探头持续压线渐进加重时间 (ms)：短触轻修、持续压线才升至急弯轴转 */
#define TRACK_HOLD_GENTLE_MS      140U
#define TRACK_HOLD_SHARP_MS       320U

/* PWM 斜坡平滑步进：每 10ms 周期最大变化量 (%)，消除阶跃顿挫 */
#define TRACK_PWM_SLEW_STEP       6

/* 连续丢线超时自动停车时间 (ms)，防止冲出赛道或拎离地面空转 */
#define TRACK_LOST_STOP_MS        3500U

/* 桌面单测探头开关：0 = 正常循迹控制电机；1 = 仅串口打印不转轮子 */
#define TRACK_DEBUG_ONLY          0

/* ============= 丝滑渐进差速循迹参数（左右 100% 等比，无顿挫） ============= */
#define TRACK_SPEED_STRAIGHT      60
#define TRACK_SPEED_GAP_FWD       60
#define TRACK_SPEED_SMALL_OUT     62
#define TRACK_SPEED_SMALL_IN      48
#define TRACK_SPEED_GENTLE_OUT    64
#define TRACK_SPEED_GENTLE_IN     44
#define TRACK_SPEED_MID_OUT       66
#define TRACK_SPEED_MID_IN        18
#define TRACK_SPEED_SHARP_OUT     68
#define TRACK_SPEED_SHARP_IN      0
#define TRACK_SPEED_CROSS         58
#define TRACK_SPEED_SEARCH_OUT    60
#define TRACK_SPEED_SEARCH_IN     (-32)
/* ============================================================================ */

void Track_Init(void);
uint8_t Track_ReadState(void);
void Track_ControlStep(uint8_t state);
void Track_SetLastDir(int8_t dir);
void Track_ResetLostTimer(void);

#endif /* TRACK_H */
