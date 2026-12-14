/** @file uart_protocol.h  v2 帧协议（USART2 PA2/PA3, 9600 8N1；$LEN,PAYLOAD*CRC8）。 */
#ifndef UART_PROTOCOL_H
#define UART_PROTOCOL_H

#include "stm32f4xx_hal.h"

/* USART2: PA2=TX, PA3=RX；HC-05/USB-TTL 交叉连接，共地 */
extern UART_HandleTypeDef huart2;

void UartProtocol_Init(void);
/** 主循环轮询解析；不阻塞电机控制。 */
void UartProtocol_Poll(void);

#endif /* UART_PROTOCOL_H */
