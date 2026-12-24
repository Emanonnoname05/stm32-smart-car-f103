#include "encoder.h"
#include "tim.h"

static int8_t s_left_sign = 1;
static int8_t s_right_sign = 1;
static int32_t s_total_left = 0;
static int32_t s_total_right = 0;

void Encoder_Init(void)
{
    s_left_sign = 1;
    s_right_sign = 1;
    s_total_left = 0;
    s_total_right = 0;

    __HAL_TIM_SET_COUNTER(&htim2, 0U);
    __HAL_TIM_SET_COUNTER(&htim3, 0U);
    (void)HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
    (void)HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
}

void Encoder_SetPolarity(int8_t left_sign, int8_t right_sign)
{
    s_left_sign = (left_sign < 0) ? -1 : 1;
    s_right_sign = (right_sign < 0) ? -1 : 1;
}

void Encoder_ResetTotal(void)
{
    s_total_left = 0;
    s_total_right = 0;
}

int16_t Encoder_ReadLeftDelta(void)
{
    int16_t delta = (int16_t)__HAL_TIM_GET_COUNTER(&htim2);
    __HAL_TIM_SET_COUNTER(&htim2, 0U);

    delta = (int16_t)(delta * s_left_sign);
#if LEFT_ENC_INVERT
    delta = (int16_t)(-delta);
#endif
    s_total_left += (int32_t)delta;
    return delta;
}

int16_t Encoder_ReadRightDelta(void)
{
    int16_t delta = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
    __HAL_TIM_SET_COUNTER(&htim3, 0U);

    delta = (int16_t)(delta * s_right_sign);
#if RIGHT_ENC_INVERT
    delta = (int16_t)(-delta);
#endif
    s_total_right += (int32_t)delta;
    return delta;
}

int32_t Encoder_GetTotalLeft(void)
{
    return s_total_left;
}

int32_t Encoder_GetTotalRight(void)
{
    return s_total_right;
}
