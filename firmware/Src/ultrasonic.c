#include "ultrasonic.h"
#include "main.h"
#include "tim.h"

static void delay_us(uint16_t us)
{
    uint16_t start = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
    while ((uint16_t)((uint16_t)__HAL_TIM_GET_COUNTER(&htim1) - start) < us)
    {
    }
}

void Ultrasonic_Init(void)
{
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);
    __HAL_TIM_SET_COUNTER(&htim1, 0U);
    (void)HAL_TIM_Base_Start(&htim1);
}

/*
 * HC-SR04 测距（严格对齐底板原理图 ZR_Anduio_EVK.SchDoc PIN11 Ultrasonic）：
 *   TRIG -> PA11 (输出 >= 10us 高电平触发)
 *   ECHO -> PA12 (输入高电平脉宽，下拉防未接悬空)
 * 换算：声速 ~343 m/s -> distance_mm = pulse_us * 343 / 2000
 */
int32_t Ultrasonic_MeasureMM(void)
{
    uint16_t t0;
    uint16_t t_rise;
    uint16_t pulse_us;
    int32_t dist_mm;

    /* 若 ECHO 当前仍为高电平，最多等待 2ms 回到低电平 */
    t0 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
    while (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_12) == GPIO_PIN_SET)
    {
        if ((uint16_t)((uint16_t)__HAL_TIM_GET_COUNTER(&htim1) - t0) > 2000U)
        {
            return -1;
        }
    }

    /* 发送触发脉冲：低 2us -> 高 12us -> 低 */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);
    delay_us(2U);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_SET);
    delay_us(12U);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);

    /* 等待 ECHO 上升沿，超时 2ms（模块未接时仅耗 2ms，绝不阻塞 100Hz 循迹） */
    t0 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
    while (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_12) == GPIO_PIN_RESET)
    {
        if ((uint16_t)((uint16_t)__HAL_TIM_GET_COUNTER(&htim1) - t0) > 2000U)
        {
            return -1;
        }
    }

    /* 记录上升沿时刻，等待 ECHO 下降沿，超时 6ms（约 102cm 量程，避免远距阻塞循迹） */
    t_rise = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
    while (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_12) == GPIO_PIN_SET)
    {
        if ((uint16_t)((uint16_t)__HAL_TIM_GET_COUNTER(&htim1) - t_rise) > 6000U)
        {
            return -1;
        }
    }

    pulse_us = (uint16_t)((uint16_t)__HAL_TIM_GET_COUNTER(&htim1) - t_rise);
    dist_mm = ((int32_t)pulse_us * 343) / 2000;

    if (dist_mm < 20 || dist_mm > 1000)
    {
        return -1;
    }
    return dist_mm;
}
