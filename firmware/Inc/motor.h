#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

/* 如果实车装反了某个轮子（发前进指令却往后转），直接把对应宏改成 1 即可，免拆线 */
#define RIGHT_MOTOR_INVERT      1
#define LEFT_MOTOR_INVERT       1

/* 1 = 互换左右电机通道（前进方向掉头 180° 后物理左右轮正好互换，一次修正所有转向逻辑） */
#define SWAP_LEFT_RIGHT_MOTORS  1

/* 左右轮默认速度平衡比例 (50~100%)：两侧完全一致，现场如需微调可用串口 [ / ] 调整 */
#define LEFT_MOTOR_SCALE_DEFAULT   100U
#define RIGHT_MOTOR_SCALE_DEFAULT  100U

/* 初始化电机 PWM（TIM4 CH3/CH4，10 kHz，占空比 0~100）并默认停机 */
void Motor_Init(void);

/* 动态调整左右轮平衡百分比（50~100%），所有模式即时生效 */
void Motor_SetTrim(uint8_t left_pct, uint8_t right_pct);
uint8_t Motor_GetLeftTrim(void);
uint8_t Motor_GetRightTrim(void);

/* 单独控制左右轮速度，范围：-100（满速反转） ~ +100（满速正转），0 为停止 */
void Motor_SetRight(int8_t speed);
void Motor_SetLeft(int8_t speed);

/* 小车整车运动接口，speed 范围：0 ~ 100 */
void Car_Forward(uint8_t speed);
void Car_Backward(uint8_t speed);
void Car_TurnLeft(uint8_t speed);      /* 原地左转：左反转、右正转 */
void Car_TurnRight(uint8_t speed);     /* 原地右转：左正转、右反转 */
void Car_TurnRightArc(uint8_t speed);  /* 差速大弯右转：左快、右慢 */
void Car_Stop(void);

#endif /* MOTOR_H */
