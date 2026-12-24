/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Smart Car Main State Machine (Track + Avoid + Manual/Qt)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motor.h"
#include "encoder.h"
#include "track.h"
#include "ultrasonic.h"
#include "avoid.h"
#include "car_cmd.h"
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
    CAR_MODE_AUTO_TRACK = 0,
    CAR_MODE_AVOIDING,
    CAR_MODE_UTURN,
    CAR_MODE_MANUAL
} car_mode_t;

typedef enum {
    MAN_STOP = 0,
    MAN_FWD,
    MAN_BACK,
    MAN_LEFT,
    MAN_RIGHT
} manual_action_t;

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    uint8_t last_raw;
    uint8_t stable;
    uint8_t cnt;
} key_state_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SCAN_PERIOD_MS       10U   /* 按键与灯光高频扫描节拍: 100 Hz (10 ms) */
#define CTRL_DIV_TICKS       1U    /* 主控状态机节拍: 1 * 10ms = 10 ms (100 Hz 高精度循迹) */
#define ULTRA_DIV_TICKS      10U   /* 超声波采样节拍: 10 * 10ms = 100 ms (满足 >=60ms) */
#define TELEM_DIV_TICKS      20U   /* 串口遥测广播节拍: 20 * 10ms = 200 ms */
#define MANUAL_SPEED_MIN     35U
#define MANUAL_SPEED_MAX     100U
#define MANUAL_SPEED_DEFAULT 65U
/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
static car_mode_t s_mode = CAR_MODE_AUTO_TRACK;
static manual_action_t s_man_act = MAN_STOP;
static uint8_t s_man_speed = MANUAL_SPEED_DEFAULT;
static uint8_t s_avoid_enable = 1U;
static uint8_t s_obs_hits = 0U;
static int32_t s_last_dist_mm = -1;

/* 底板 3 颗独立按键（低电平按下）：SW1=PB5(模式切换), SW2=PA8(掉头), SW3=PB0(避障开关) */
static key_state_t s_keys[3] = {
    { GPIOB, GPIO_PIN_5, 1U, 1U, 0U },
    { GPIOA, GPIO_PIN_8, 1U, 1U, 0U },
    { GPIOB, GPIO_PIN_0, 1U, 1U, 0U }
};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);

/* USER CODE BEGIN 0 */
static const char *mode_name(car_mode_t m)
{
    switch (m)
    {
        case CAR_MODE_AUTO_TRACK: return "AUTO";
        case CAR_MODE_AVOIDING:   return "AVOID";
        case CAR_MODE_UTURN:      return "UTURN";
        case CAR_MODE_MANUAL:     return "MANUAL";
        default:                  return "UNKNOWN";
    }
}

static void report_telemetry(uint8_t track_data)
{
    char buf[128];
    uint8_t b2 = (track_data >> 2) & 1U;
    uint8_t b1 = (track_data >> 1) & 1U;
    uint8_t b0 = track_data & 1U;
    int16_t enc_l = Encoder_ReadLeftDelta();
    int16_t enc_r = Encoder_ReadRightDelta();

    if (s_last_dist_mm >= 0) {
        (void)snprintf(buf, sizeof(buf),
                       "MODE=%s | TRACK=%u (%u%u%u) | DIST=%ld.%ldcm | AVOID=%s | SPD=%u | TRIM=%u/%u | ENC=%d,%d\r\n",
                       mode_name(s_mode),
                       (unsigned)track_data, (unsigned)b2, (unsigned)b1, (unsigned)b0,
                       (long)(s_last_dist_mm / 10), (long)(s_last_dist_mm % 10),
                       s_avoid_enable ? "ON" : "OFF",
                       (unsigned)s_man_speed,
                       (unsigned)Motor_GetLeftTrim(), (unsigned)Motor_GetRightTrim(),
                       (int)enc_l, (int)enc_r);
    } else {
        (void)snprintf(buf, sizeof(buf),
                       "MODE=%s | TRACK=%u (%u%u%u) | DIST=--- | AVOID=%s | SPD=%u | TRIM=%u/%u | ENC=%d,%d\r\n",
                       mode_name(s_mode),
                       (unsigned)track_data, (unsigned)b2, (unsigned)b1, (unsigned)b0,
                       s_avoid_enable ? "ON" : "OFF",
                       (unsigned)s_man_speed,
                       (unsigned)Motor_GetLeftTrim(), (unsigned)Motor_GetRightTrim(),
                       (int)enc_l, (int)enc_r);
    }
    CarCmd_SendString(buf);
}

static void switch_mode(car_mode_t new_mode, const char *reason)
{
    s_mode = new_mode;
    s_obs_hits = 0U;
    if (new_mode == CAR_MODE_MANUAL) {
        s_man_act = MAN_STOP;
        Car_Stop();
    } else if (new_mode == CAR_MODE_AUTO_TRACK) {
        Track_ResetLostTimer();
    }
    if (reason != NULL) {
        CarCmd_SendString(reason);
    }
}

static void apply_manual_action(void)
{
    switch (s_man_act)
    {
        case MAN_FWD:   Car_Forward(s_man_speed);   break;
        case MAN_BACK:  Car_Backward(s_man_speed);  break;
        case MAN_LEFT:  Car_TurnRight(s_man_speed); break;
        case MAN_RIGHT: Car_TurnLeft(s_man_speed);  break;
        case MAN_STOP:
        default:        Car_Stop();                 break;
    }
}

static void handle_cmd_char(uint8_t raw, uint32_t now_ms, uint8_t track_data)
{
    uint8_t c = raw;
    if (c >= 'a' && c <= 'z') {
        c = (uint8_t)(c - ('a' - 'A'));
    }

    switch (c)
    {
        case 'A':
            switch_mode(CAR_MODE_AUTO_TRACK, "[EVENT] Mode -> AUTO_TRACK\r\n");
            break;

        case 'M':
            switch_mode(CAR_MODE_MANUAL, "[EVENT] Mode -> MANUAL (Stop)\r\n");
            break;

        case 'W':
        case 'F':
            if (s_mode != CAR_MODE_MANUAL) {
                switch_mode(CAR_MODE_MANUAL, "[EVENT] Auto -> MANUAL (Forward)\r\n");
            }
            s_man_act = MAN_FWD;
            apply_manual_action();
            break;

        case 'X':
        case 'B':
            if (s_mode != CAR_MODE_MANUAL) {
                switch_mode(CAR_MODE_MANUAL, "[EVENT] Auto -> MANUAL (Backward)\r\n");
            }
            s_man_act = MAN_BACK;
            apply_manual_action();
            break;

        case 'L':
            if (s_mode != CAR_MODE_MANUAL) {
                switch_mode(CAR_MODE_MANUAL, "[EVENT] Auto -> MANUAL (Left)\r\n");
            }
            s_man_act = MAN_LEFT;
            apply_manual_action();
            break;

        case 'R':
            if (s_mode != CAR_MODE_MANUAL) {
                switch_mode(CAR_MODE_MANUAL, "[EVENT] Auto -> MANUAL (Right)\r\n");
            }
            s_man_act = MAN_RIGHT;
            apply_manual_action();
            break;

        case 'S':
        case '0':
            switch_mode(CAR_MODE_MANUAL, "[EVENT] Emergency STOP -> MANUAL\r\n");
            break;

        case 'U':
            s_obs_hits = 0U;
            s_mode = CAR_MODE_UTURN;
            UTurn_Start(now_ms);
            CarCmd_SendString("[EVENT] Start 180 deg U-Turn\r\n");
            break;

        case 'O':
            s_avoid_enable = s_avoid_enable ? 0U : 1U;
            s_obs_hits = 0U;
            CarCmd_SendString(s_avoid_enable ? "[EVENT] Avoid -> ON\r\n" : "[EVENT] Avoid -> OFF\r\n");
            break;

        case '+':
            if (s_man_speed <= (uint8_t)(MANUAL_SPEED_MAX - 10U)) {
                s_man_speed = (uint8_t)(s_man_speed + 10U);
            } else {
                s_man_speed = MANUAL_SPEED_MAX;
            }
            if (s_mode == CAR_MODE_MANUAL) {
                apply_manual_action();
            }
            break;

        case '-':
            if (s_man_speed >= (uint8_t)(MANUAL_SPEED_MIN + 10U)) {
                s_man_speed = (uint8_t)(s_man_speed - 10U);
            } else {
                s_man_speed = MANUAL_SPEED_MIN;
            }
            if (s_mode == CAR_MODE_MANUAL) {
                apply_manual_action();
            }
            break;

        case '1': case '2': case '3': case '4': case '5':
        case '6': case '7': case '8': case '9':
        {
            uint16_t spd = (uint16_t)(35U + ((uint16_t)(c - '1') * 75U) / 10U);
            if (spd > MANUAL_SPEED_MAX) {
                spd = MANUAL_SPEED_MAX;
            }
            s_man_speed = (uint8_t)spd;
            if (s_mode == CAR_MODE_MANUAL) {
                apply_manual_action();
            }
            break;
        }

        case '[':
        {
            uint8_t l = Motor_GetLeftTrim();
            l = (l > 53U) ? (uint8_t)(l - 3U) : 50U;
            Motor_SetTrim(l, Motor_GetRightTrim());
            if (s_mode == CAR_MODE_MANUAL) {
                apply_manual_action();
            }
            report_telemetry(track_data);
            break;
        }

        case ']':
        {
            uint8_t l = Motor_GetLeftTrim();
            l = (l < 97U) ? (uint8_t)(l + 3U) : 100U;
            Motor_SetTrim(l, Motor_GetRightTrim());
            if (s_mode == CAR_MODE_MANUAL) {
                apply_manual_action();
            }
            report_telemetry(track_data);
            break;
        }

        case '?':
            report_telemetry(track_data);
            break;

        default:
            break;
    }
}

/*
 * 10 ms 调用一次，连续 2 次 (10~20 ms) 稳定采样判为轻触按下沿
 */
static uint8_t key_pressed_event(uint8_t idx)
{
    uint8_t raw = (HAL_GPIO_ReadPin(s_keys[idx].port, s_keys[idx].pin) == GPIO_PIN_RESET) ? 0U : 1U;
    if (raw == s_keys[idx].last_raw) {
        if (s_keys[idx].cnt < 1U) {
            s_keys[idx].cnt++;
        }
    } else {
        s_keys[idx].last_raw = raw;
        s_keys[idx].cnt = 0U;
    }

    if (s_keys[idx].cnt >= 1U && raw != s_keys[idx].stable) {
        s_keys[idx].stable = raw;
        if (raw == 0U) {
            return 1U; /* 稳定按下沿 */
        }
    }
    return 0U;
}

/*
 * PC13 模式指示灯（Blue Pill 低电平点亮：RESET=亮，SET=灭）：
 *   MANUAL (手动/待命)       -> 常亮
 *   AUTO_TRACK + Avoid ON    -> 均匀慢闪 (亮 300ms / 灭 300ms)
 *   AUTO_TRACK + Avoid OFF   -> 双闪提示 (900ms 周期: 亮100-灭100-亮100-灭600)
 *   AVOIDING (避障绕行中)    -> 急促快闪 (亮 80ms / 灭 80ms)
 *   UTURN (180° 掉头中)      -> 高频爆闪 (亮 50ms / 灭 50ms)
 */
static void update_mode_led(uint32_t now_ms)
{
    uint8_t led_on = 0U;

    switch (s_mode)
    {
        case CAR_MODE_MANUAL:
            led_on = 1U;
            break;

        case CAR_MODE_AUTO_TRACK:
            if (s_avoid_enable) {
                led_on = ((now_ms % 600U) < 300U) ? 1U : 0U;
            } else {
                uint32_t p = now_ms % 900U;
                led_on = ((p < 100U) || (p >= 200U && p < 300U)) ? 1U : 0U;
            }
            break;

        case CAR_MODE_AVOIDING:
            led_on = ((now_ms % 160U) < 80U) ? 1U : 0U;
            break;

        case CAR_MODE_UTURN:
            led_on = ((now_ms % 100U) < 50U) ? 1U : 0U;
            break;

        default:
            led_on = 0U;
            break;
    }

    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, led_on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}
/* USER CODE END 0 */

int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();

  /* USER CODE BEGIN 2 */
  Motor_Init();
  Encoder_Init();
  Track_Init();
  Ultrasonic_Init();
  CarCmd_Init();

  CarCmd_SendString("\r\n=== SmartCar Ready (USB:115200 / BT:9600) ===\r\n");
  CarCmd_SendString("CMD: A=Auto M=Manual W/F=Fwd X/B=Back L=Left R=Right S=Stop U=UTurn O=Avoid +/-=Spd\r\n");
  CarCmd_SendString("KEY: SW1(PB5)=Auto/Manual SW2(PA8)=UTurn SW3(PB0)=Avoid ON/OFF\r\n");

  /* 上电后安全等待 2 秒并闪烁 PC13，防止一上电车就冲出去 */
  for (int i = 0; i < 4; i++) {
      HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
      HAL_Delay(500U);
  }
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  switch_mode(CAR_MODE_AUTO_TRACK, "[EVENT] Startup -> AUTO_TRACK (Avoid=ON)\r\n");

  uint32_t last_scan_tick = HAL_GetTick();
  uint32_t ctrl_div = 0U;
  uint32_t ultra_div = 0U;
  uint32_t telem_div = 0U;
  /* USER CODE END 2 */

  while (1)
  {
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - last_scan_tick) < SCAN_PERIOD_MS) {
      continue;
    }
    last_scan_tick = now;

    /* 实时更新 PC13 模式指示灯（脱离电脑也能一眼分辨模式与避障状态） */
    update_mode_led(now);

    uint8_t track_data = Track_ReadState();

    /* 1. 优先响应双串口全部待处理指令（可随时打断自动/避障/掉头） */
    uint8_t cmd_ch = 0U;
    while (CarCmd_Pop(&cmd_ch)) {
      handle_cmd_char(cmd_ch, now, track_data);
    }

    /* 2. 高频轻触扫描底板 3 颗独立按键 (10ms 采样, ~20ms 响应) */
    if (key_pressed_event(0U)) { /* SW1: 自动 <-> 手动 */
      if (s_mode == CAR_MODE_MANUAL) {
        switch_mode(CAR_MODE_AUTO_TRACK, "[KEY] SW1 -> AUTO_TRACK\r\n");
      } else {
        switch_mode(CAR_MODE_MANUAL, "[KEY] SW1 -> MANUAL (Stop)\r\n");
      }
      update_mode_led(now);
    }
    if (key_pressed_event(1U)) { /* SW2: 一键 180° 掉头寻线 */
      s_obs_hits = 0U;
      s_mode = CAR_MODE_UTURN;
      UTurn_Start(now);
      CarCmd_SendString("[KEY] SW2 -> Start U-Turn\r\n");
      update_mode_led(now);
    }
    if (key_pressed_event(2U)) { /* SW3: 避障开/关 */
      s_avoid_enable = s_avoid_enable ? 0U : 1U;
      s_obs_hits = 0U;
      CarCmd_SendString(s_avoid_enable ? "[KEY] SW3 -> Avoid ON\r\n" : "[KEY] SW3 -> Avoid OFF\r\n");
      update_mode_led(now);
    }

    /* 3. 每 100 ms 测一次超声波距离（避障关闭的纯循迹模式跳过触发，零阻塞盯黑线） */
    if (++ultra_div >= ULTRA_DIV_TICKS) {
      ultra_div = 0U;
      if (!(s_mode == CAR_MODE_AUTO_TRACK && !s_avoid_enable)) {
        s_last_dist_mm = Ultrasonic_MeasureMM();
      }

      if (s_mode == CAR_MODE_AUTO_TRACK && s_avoid_enable) {
        if (s_last_dist_mm > 0 && s_last_dist_mm < AVOID_TRIGGER_MM) {
          if (++s_obs_hits >= AVOID_DEBOUNCE_COUNT) {
            s_obs_hits = 0U;
            s_mode = CAR_MODE_AVOIDING;
            Avoid_Start(now);
            CarCmd_SendString("[EVENT] Obstacle! Start AVOID bypass\r\n");
          }
        } else {
          s_obs_hits = 0U;
        }
      }
    }

    /* 4. 每 20 ms 按当前状态机模式执行电机控制 */
    if (++ctrl_div >= CTRL_DIV_TICKS) {
      ctrl_div = 0U;
      switch (s_mode)
      {
        case CAR_MODE_AUTO_TRACK:
          Track_ControlStep(track_data);
          break;

        case CAR_MODE_AVOIDING:
        {
          avoid_result_t r = Avoid_Step(now, track_data);
          if (r == AVOID_DONE_ON_LINE) {
            switch_mode(CAR_MODE_AUTO_TRACK, "[EVENT] AVOID done -> back on line (AUTO)\r\n");
          } else if (r == AVOID_TIMEOUT_LOST) {
            switch_mode(CAR_MODE_MANUAL, "[EVENT] AVOID timeout -> STOP (MANUAL)\r\n");
          }
          break;
        }

        case CAR_MODE_UTURN:
        {
          avoid_result_t r = UTurn_Step(now, track_data);
          if (r == AVOID_DONE_ON_LINE) {
            switch_mode(CAR_MODE_AUTO_TRACK, "[EVENT] U-Turn done -> reverse AUTO_TRACK\r\n");
          } else if (r == AVOID_TIMEOUT_LOST) {
            switch_mode(CAR_MODE_MANUAL, "[EVENT] U-Turn timeout -> STOP (MANUAL)\r\n");
          }
          break;
        }

        case CAR_MODE_MANUAL:
        default:
          apply_manual_action();
          break;
      }
    }

    /* 5. 每 200 ms 向双串口广播标准化遥测行 */
    if (++telem_div >= TELEM_DIV_TICKS) {
      telem_div = 0U;
      report_telemetry(track_data);
    }
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}
#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file;
  (void)line;
}
#endif
