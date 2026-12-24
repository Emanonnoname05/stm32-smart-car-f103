#include "car_cmd.h"
#include "usart.h"
#include <string.h>

#define CMD_RB_SIZE  32U

static volatile uint8_t s_rb[CMD_RB_SIZE];
static volatile uint8_t s_head = 0U;
static volatile uint8_t s_tail = 0U;

static uint8_t s_rx1_byte = 0U;
static uint8_t s_rx2_byte = 0U;
static uint8_t s_tx1_buf[128];
static uint8_t s_tx2_buf[128];

static void rb_push(uint8_t b)
{
    /* 忽略回车换行，便于 XCOM 勾选“发送新行”使用 */
    if (b == '\r' || b == '\n' || b == ' ') {
        return;
    }
    uint8_t next = (uint8_t)((s_head + 1U) % CMD_RB_SIZE);
    if (next != s_tail) {
        s_rb[s_head] = b;
        s_head = next;
    }
}

void CarCmd_Init(void)
{
    s_head = 0U;
    s_tail = 0U;
    (void)HAL_UART_Receive_IT(&huart1, &s_rx1_byte, 1U);
    (void)HAL_UART_Receive_IT(&huart2, &s_rx2_byte, 1U);
}

int CarCmd_Pop(uint8_t *out_ch)
{
    if (s_tail == s_head) {
        return 0;
    }
    *out_ch = s_rb[s_tail];
    s_tail = (uint8_t)((s_tail + 1U) % CMD_RB_SIZE);
    return 1;
}

void CarCmd_SendString(const char *str)
{
    if (str == NULL) {
        return;
    }
    uint16_t len = (uint16_t)strlen(str);
    if (len == 0U) {
        return;
    }
    uint32_t t0 = HAL_GetTick();
    while (huart1.gState != HAL_UART_STATE_READY && (uint32_t)(HAL_GetTick() - t0) < 10U) {
    }
    if (huart1.gState == HAL_UART_STATE_READY) {
        uint16_t tx1_len = (len > (uint16_t)sizeof(s_tx1_buf)) ? (uint16_t)sizeof(s_tx1_buf) : len;
        memcpy(s_tx1_buf, str, tx1_len);
        (void)HAL_UART_Transmit_IT(&huart1, s_tx1_buf, tx1_len);
    }
    if (huart2.gState == HAL_UART_STATE_READY) {
        uint16_t tx2_len = (len > (uint16_t)sizeof(s_tx2_buf)) ? (uint16_t)sizeof(s_tx2_buf) : len;
        memcpy(s_tx2_buf, str, tx2_len);
        (void)HAL_UART_Transmit_IT(&huart2, s_tx2_buf, tx2_len);
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        rb_push(s_rx1_byte);
        (void)HAL_UART_Receive_IT(&huart1, &s_rx1_byte, 1U);
    } else if (huart->Instance == USART2) {
        rb_push(s_rx2_byte);
        (void)HAL_UART_Receive_IT(&huart2, &s_rx2_byte, 1U);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        __HAL_UART_CLEAR_OREFLAG(huart);
        (void)HAL_UART_Receive_IT(&huart1, &s_rx1_byte, 1U);
    } else if (huart->Instance == USART2) {
        __HAL_UART_CLEAR_OREFLAG(huart);
        (void)HAL_UART_Receive_IT(&huart2, &s_rx2_byte, 1U);
    }
}
