/**
 * @file uart_protocol.c
 * @brief 麦轮串口协议 v2：USART2 PA2(TX)/PA3(RX), 9600 8N1。
 *
 * 推荐帧（ASCII）：
 *   $<LEN>,<PAYLOAD>*<CRC8HEX>\r\n
 *   LEN     = PAYLOAD 的 ASCII 字节数（十进制，1..64）
 *   PAYLOAD = 命令[,参数...]，大写 ASCII，不可含 '*' / CR / LF
 *   CRC8    = CRC-8/CCITT (poly 0x07, init 0x00) 只覆盖 PAYLOAD，2 位大写十六进制
 * 例：$10,MV,136,0,0*XX
 *
 * 响应同样使用上述帧格式；兼容旧的无帧头行协议（不推荐，仅过渡用）。
 *
 * 命令（v2 统一约定）：
 *   V                              -> RC-CAR V2.0
 *   P                              -> PONG
 *   S                              -> OK STOP（短路制动）
 *   MV,<vx>,<vy>,<wz_mrad>         -> OK MV（vx/vy mm/s，wz mrad/s）
 *   W,<wFL>,<wFR>,<wRL>,<wRR>      -> OK W（-1000..1000；统一轮序 FL,FR,RL,RR）
 * 说明：MV/W 不带 ms；由 100 ms 通信超时和上位机松手发送 S/零速保证停车。
 * 只实现 MV/W/S/V/P；协议 v1 的 M/F/B/L/R 不再使用。
 */
#include "uart_protocol.h"
#include "chassis_control.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

UART_HandleTypeDef huart2;

#define UART_BAUD             9600u
#define UART_RX_BUF_SIZE      256u
#define UART_LINE_SIZE        128u
#define UART_PAYLOAD_MAX      64u
#define UART_TIMEOUT_MS       50u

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
    if (next == g_rx_tail) return; /* 溢出丢弃新字节 */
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

static void send_raw(const char *s)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)s, (uint16_t)strlen(s), UART_TIMEOUT_MS);
}

static uint8_t crc8_ccitt(const uint8_t *data, size_t len)
{
    uint8_t crc = 0x00u;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8u; ++b) {
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x07u) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

/* 回复帧：$LEN,PAYLOAD*CRC\r\n */
static void send_frame(const char *payload)
{
    char buf[UART_LINE_SIZE];
    size_t n = strlen(payload);
    if (n > UART_PAYLOAD_MAX) return;
    uint8_t crc = crc8_ccitt((const uint8_t *)payload, n);
    int m = snprintf(buf, sizeof(buf), "$%u,%s*%02X\r\n", (unsigned)n, payload, (unsigned)crc);
    if (m > 0 && (size_t)m < sizeof(buf)) {
        HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)m, UART_TIMEOUT_MS);
    }
}

static void reply(const char *payload, int framed)
{
    if (framed) send_frame(payload);
    else {
        send_raw(payload);
        send_raw("\r\n");
    }
}

static float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static void handle_payload(const char *payload, int framed)
{
    int vx, vy, wz_mrad;
    int w0, w1, w2, w3;

    if (strcmp(payload, "V") == 0) { reply("RC-CAR V2.0", framed); return; }
    if (strcmp(payload, "P") == 0) { reply("PONG", framed); return; }
    if (strcmp(payload, "S") == 0) {
        Chassis_EmergencyStop();
        reply("OK STOP", framed);
        return;
    }
    /* MV：vx/vy mm/s，wz mrad/s；忽略旧协议可能带的第 5 个 ms 字段 */
    if (sscanf(payload, "MV,%d,%d,%d", &vx, &vy, &wz_mrad) == 3) {
        Chassis_SetBodyVelocity((float)vx / 1000.0f,
                                (float)vy / 1000.0f,
                                (float)wz_mrad / 1000.0f);
        reply("OK MV", framed);
        return;
    }
    /* W：统一轮序 FL,FR,RL,RR；-1000..1000 归一化到单轮最大线速度 */
    if (sscanf(payload, "W,%d,%d,%d,%d", &w0, &w1, &w2, &w3) == 4) {
        float maxw = CHASSIS_MAX_WHEEL_MPS;
        float w[4];
        w[0] = clampf((float)w0, -1000.0f, 1000.0f) / 1000.0f * maxw;
        w[1] = clampf((float)w1, -1000.0f, 1000.0f) / 1000.0f * maxw;
        w[2] = clampf((float)w2, -1000.0f, 1000.0f) / 1000.0f * maxw;
        w[3] = clampf((float)w3, -1000.0f, 1000.0f) / 1000.0f * maxw;
        /* 轮速正解为车体速度，再交给车体逆解/速度闭环 */
        float bvx = 0.25f * (w[0] + w[1] + w[2] + w[3]);
        float bvy = 0.25f * (-w[0] + w[1] + w[2] - w[3]);
        float bwz = (-w[0] + w[1] - w[2] + w[3]) / (4.0f * CHASSIS_K_M);
        Chassis_SetBodyVelocity(bvx, bvy, bwz);
        reply("OK W", framed);
        return;
    }
    reply("ERR CMD", framed);
}

static int hex_val(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static void handle_line(char *line)
{
    while (*line == ' ' || *line == '\t') ++line;
    size_t n = strlen(line);
    while (n > 0 && (line[n - 1] == ' ' || line[n - 1] == '\t')) line[--n] = '\0';
    if (n == 0) return;

    if (line[0] != '$') {
        /* 兼容旧的无帧头 ASCII 行；不建议用于最终上位机 */
        handle_payload(line, 0);
        return;
    }

    /* $LEN,PAYLOAD*CRC8 */
    char *p = line + 1;
    char *comma = strchr(p, ',');
    if (comma == NULL) { send_frame("ERR FRAME"); return; }
    *comma = '\0';
    char *endp = NULL;
    unsigned long len = strtoul(p, &endp, 10);
    if (endp == p || *endp != '\0' || len == 0 || len > UART_PAYLOAD_MAX) {
        send_frame("ERR LEN");
        return;
    }
    char *payload = comma + 1;
    char *star = strchr(payload, '*');
    if (star == NULL) { send_frame("ERR FRAME"); return; }
    *star = '\0';
    if (strlen(payload) != len) { send_frame("ERR LEN"); return; }
    if (star[1] == '\0' || star[2] == '\0' || star[3] != '\0') {
        send_frame("ERR CRC");
        return;
    }
    int hi = hex_val(star[1]), lo = hex_val(star[2]);
    if (hi < 0 || lo < 0) { send_frame("ERR CRC"); return; }
    uint8_t want = (uint8_t)((hi << 4) | lo);
    uint8_t got = crc8_ccitt((const uint8_t *)payload, len);
    if (want != got) { send_frame("ERR CRC"); return; }
    handle_payload(payload, 1);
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
