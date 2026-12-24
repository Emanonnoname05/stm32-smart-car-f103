#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

/* Manual polarity override if needed (0 = normal, 1 = invert) */
#define LEFT_ENC_INVERT   0
#define RIGHT_ENC_INVERT  0

/* Start TIM2 (PA0/PA1, left) and TIM3 (PA6/PA7, right) in 4x quadrature mode */
void Encoder_Init(void);

/* Set runtime sign (+1 or -1), typically from startup auto-calibration */
void Encoder_SetPolarity(int8_t left_sign, int8_t right_sign);

/* Reset accumulated pulse counters */
void Encoder_ResetTotal(void);

/* Read signed pulse delta since last call and reset hardware counter */
int16_t Encoder_ReadLeftDelta(void);
int16_t Encoder_ReadRightDelta(void);

/* Read accumulated signed pulse counts */
int32_t Encoder_GetTotalLeft(void);
int32_t Encoder_GetTotalRight(void);

#endif /* ENCODER_H */
