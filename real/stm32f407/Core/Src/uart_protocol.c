/**
 * @file uart_protocol.c
 * @brief 麦轮 ASCII 遥控协议：USART2 PA2(TX)/PA3(RX), 9600 8N1, 行协议。
 *
 * 支持：V/P/MV/S
 *   V                 -> RC-CAR V1.0
 *   P                 -> PONG
 *   MV,<vx>,<vy>,<wz_mrad>[,<ms>] -> OK MV
 *   S                 -> OK STOP（立即短路制动）
 *
 * 单位：vx/vy=mm/s，wz=mrad/s；与队友 mecanum_ik.h 约定一致。
 * 松开遥控/按键：上位机应发 MV,0,0,0 或 S；若没发，固件 100ms 超时制动。
 */
#include "uart_protocol.h"
#include "chassis_control.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

UART_HandleTypeDef huart2;

#define UART_BAUD             9600u
#define UART_RX_BUF_SIZE      256u
#define UART_LINE_SIZE        80u

static uint8_t g_rx_byte;
static volatile uint8_t g_rx_buf[UART_RX_BUF_SIZE];
static volatile uint16_t g_rx_head;
static volatile uint16_t g_rx_tail;
static char g_line[UART_LINE_SIZE];
static uint16_t g_line_len;

static int ring_pop(uint8_t *out)
{
    if (g_rx_head == g_rx_tail) return 0;
    *out = g_rx_buf[g_rx_tail];
    g_rx_tail = (uint16_t)((g_rx_tail + 1u) % UART_RX_BUF_SIZE);
    return 1;
}

static void ring_push(uint8_t b)
{
    uint16_t next = (uint16_t)((g_rx_head + 1u) % UART_RX_BUF_SIZE);
    if (next == g_rx_tail) return; /* 溢出丢新字节 */
    g_rx_buf[g_rx_head] = b;
    g_rx_head = next;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        ring_push(g_rx_byte);
        HAL_UART_Receive_IT(&huart2, &g_rx_byte, 1);
    }
}

static void send_str(const char *s)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)s, (uint16_t)strlen(s), 50);
}

static void handle_line(char *line)
{
    /* 统一去空白 */
    while (*line == ' ' || *line == '\t') ++line;
    size_t n = strlen(line);
    while (n > 0 && (line[n - 1] == ' ' || line[n - 1] == '\t')) line[--n] = '\0';
    if (n == 0) return;

    if (strcmp(line, "V") == 0) { send_str("RC-CAR V1.0\r\n"); return; }
    if (strcmp(line, "P") == 0) { send_str("PONG\r\n"); return; }
    if (strcmp(line, "S") == 0) {
        Chassis_EmergencyStop();
        send_str("OK STOP\r\n");
        return;
    }
    int vx, vy, wz_mrad, ms = 0;
    if (sscanf(line, "MV,%d,%d,%d,%d", &vx, &vy, &wz_mrad, &ms) >= 3) {
        /* mm/s -> m/s；mrad/s -> rad/s；ms 仅作为协议兼容字段，实际由 100ms 超时兜底 */
        Chassis_SetBodyVelocity((float)vx / 1000.0f,
                                (float)vy / 1000.0f,
                                (float)wz_mrad / 1000.0f);
        send_str("OK MV\r\n");
        (void)ms;
        return;
    }
    send_str("ERR\r\n");
}

void UartProtocol_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();

    gpio.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &gpio);

    huart2.Instance = USART2;
    huart2.Init.BaudRate = UART_BAUD;
    huart2.Init.WordLength = UART_WORDLENGTH_8B;
    huart2.Init.StopBits = UART_STOPBITS_1;
    huart2.Init.Parity = UART_PARITY_NONE;
    huart2.Init.Mode = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart2) != HAL_OK) Error_Handler();

    HAL_NVIC_SetPriority(USART2_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
    HAL_UART_Receive_IT(&huart2, &g_rx_byte, 1);
}

void UartProtocol_Poll(void)
{
    uint8_t b;
    while (ring_pop(&b)) {
        if (b == '\r' || b == '\n') {
            if (g_line_len > 0) {
                g_line[g_line_len] = '\0';
                handle_line(g_line);
                g_line_len = 0;
            }
        } else if (g_line_len < (UART_LINE_SIZE - 1u)) {
            g_line[g_line_len++] = (char)b;
        } else {
            g_line_len = 0; /* 超长丢行 */
        }
    }
}
