#include "motor.h"
#include "main.h"
#include "tim.h"

/* 柔和起步助推：仅从静止 (0) 启动瞬间给 25ms 72% 脉冲打破静摩擦，运行中绝不猛冲 */
#define MOTOR_KICK_MS   25U
#define MOTOR_KICK_PWM  72

static uint8_t s_left_trim = LEFT_MOTOR_SCALE_DEFAULT;
static uint8_t s_right_trim = RIGHT_MOTOR_SCALE_DEFAULT;
static int8_t s_left_prev_dir = 0;
static int8_t s_right_prev_dir = 0;
static uint8_t s_vehicle_stopped = 1U;
static uint32_t s_kick_until = 0U;

/* 限幅到 -100 ~ +100 */
static int8_t clamp_speed(int8_t speed)
{
    if (speed > 100) return 100;
    if (speed < -100) return -100;
    return speed;
}

static int8_t apply_trim(int8_t speed, uint8_t pct)
{
    int32_t scaled;
    if (speed == 0) {
        return 0;
    }
    scaled = ((int32_t)speed * (int32_t)pct) / 100;
    if (scaled == 0) {
        scaled = (speed > 0) ? 1 : -1;
    }
    return clamp_speed((int8_t)scaled);
}

static int8_t apply_kickstart(int8_t speed, int8_t *prev_dir)
{
    int8_t dir = 0;
    uint32_t now = HAL_GetTick();
    if (speed > 0) {
        dir = 1;
    } else if (speed < 0) {
        dir = -1;
    }

    *prev_dir = dir;

    if (dir == 0) {
        if (s_left_prev_dir == 0 && s_right_prev_dir == 0) {
            s_vehicle_stopped = 1U;
            s_kick_until = now;
        }
        return 0;
    }

    /* 仅当整车从完全静止启动时才共享一次破静摩擦助推窗口 */
    if (s_vehicle_stopped != 0U) {
        s_vehicle_stopped = 0U;
        s_kick_until = now + MOTOR_KICK_MS;
    }

    if ((int32_t)(s_kick_until - now) > 0) {
        int8_t mag = (speed > 0) ? speed : (int8_t)(-speed);
        if (mag < MOTOR_KICK_PWM) {
            return (dir > 0) ? MOTOR_KICK_PWM : (int8_t)(-MOTOR_KICK_PWM);
        }
    }
    return speed;
}

/* 底层通道 A: IN1=PB12, IN2=PB13, PWMA=PB8 (TIM4_CH3) */
static void hw_set_channel_a(int8_t speed)
{
#if RIGHT_MOTOR_INVERT
    speed = (int8_t)(-speed);
#endif
    if (speed > 0) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, (uint32_t)speed);
    } else if (speed < 0) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, (uint32_t)(-speed));
    } else {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0U);
    }
}

/* 底层通道 B: IN3=PB14, IN4=PB15, PWMB=PB9 (TIM4_CH4) */
static void hw_set_channel_b(int8_t speed)
{
#if LEFT_MOTOR_INVERT
    speed = (int8_t)(-speed);
#endif
    if (speed > 0) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, (uint32_t)speed);
    } else if (speed < 0) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, (uint32_t)(-speed));
    } else {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 0U);
    }
}

void Motor_SetTrim(uint8_t left_pct, uint8_t right_pct)
{
    if (left_pct < 50U) left_pct = 50U;
    if (left_pct > 100U) left_pct = 100U;
    if (right_pct < 50U) right_pct = 50U;
    if (right_pct > 100U) right_pct = 100U;
    s_left_trim = left_pct;
    s_right_trim = right_pct;
}

uint8_t Motor_GetLeftTrim(void)
{
    return s_left_trim;
}

uint8_t Motor_GetRightTrim(void)
{
    return s_right_trim;
}

void Motor_Init(void)
{
    Car_Stop();
    /* 启动 TIM4 CH3 (PB8) 与 CH4 (PB9) PWM 输出 */
    (void)HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
    (void)HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);
}

void Motor_SetRight(int8_t speed)
{
    speed = apply_trim(clamp_speed(speed), s_right_trim);
    speed = apply_kickstart(speed, &s_right_prev_dir);
#if SWAP_LEFT_RIGHT_MOTORS
    hw_set_channel_b(speed);
#else
    hw_set_channel_a(speed);
#endif
}

void Motor_SetLeft(int8_t speed)
{
    speed = apply_trim(clamp_speed(speed), s_left_trim);
    speed = apply_kickstart(speed, &s_left_prev_dir);
#if SWAP_LEFT_RIGHT_MOTORS
    hw_set_channel_a(speed);
#else
    hw_set_channel_b(speed);
#endif
}

void Car_Forward(uint8_t speed)
{
    int8_t s = (speed > 100U) ? 100 : (int8_t)speed;
    Motor_SetLeft(s);
    Motor_SetRight(s);
}

void Car_Backward(uint8_t speed)
{
    int8_t s = (speed > 100U) ? 100 : (int8_t)speed;
    Motor_SetLeft((int8_t)(-s));
    Motor_SetRight((int8_t)(-s));
}

void Car_TurnLeft(uint8_t speed)
{
    int8_t s = (speed > 100U) ? 100 : (int8_t)speed;
    Motor_SetLeft((int8_t)(-s));
    Motor_SetRight(s);
}

void Car_TurnRight(uint8_t speed)
{
    int8_t s = (speed > 100U) ? 100 : (int8_t)speed;
    Motor_SetLeft(s);
    Motor_SetRight((int8_t)(-s));
}

void Car_TurnRightArc(uint8_t speed)
{
    int8_t s = (speed > 100U) ? 100 : (int8_t)speed;
    Motor_SetLeft(s);
    Motor_SetRight((int8_t)(s / 2));
}

void Car_Stop(void)
{
    Motor_SetLeft(0);
    Motor_SetRight(0);
}
