#ifndef ULTRASONIC_H
#define ULTRASONIC_H

#include <stdint.h>

/* 初始化 HC-SR04 超声波模块（TRIG=PA11, ECHO=PA12, TIM1 1us 计数） */
void Ultrasonic_Init(void);

/* 触发一次测距并返回距离（单位：mm）；有效范围 20~4000 mm，超时/无回波返回 -1 */
int32_t Ultrasonic_MeasureMM(void);

#endif /* ULTRASONIC_H */
