#ifndef __SERIAL_H
#define __SERIAL_H

#include <stdio.h>
#include <stdint.h>
#include <string.h>

/* 串口发送超时（毫秒）
    115200bps: 单字节 ~87us, 100字节 ~8.7ms
    50ms 提供 ~5.7x 安全余量，远小于看门狗周期 */
#define SERIAL_TX_TIMEOUT_MS    50U

#define UARTPORT huart1
#define UARTInstance USART1

// #define UARTPORT huart7
// #define UARTInstance UART7

/*环形缓冲区*/
#define RX_BUF_SIZE 256
extern volatile uint8_t rx_buf[RX_BUF_SIZE];
extern volatile uint16_t rx_write_idx ;  // 中断写入位置
extern volatile uint16_t rx_read_idx ;  // 主循环读取位置


extern volatile uint8_t Serial_RxData;
extern volatile uint8_t Serial_RxFlag;

void Serial_Init(void);
void Serial_SendByte(uint8_t Byte);
void Serial_SendArray(uint8_t *Array, uint16_t Length);
void Serial_SendString(char *String);
void Serial_SendNumber(uint32_t Number, uint8_t Length);
void Serial_Printf(char *format, ...);

uint8_t Serial_GetRxFlag(void);
uint8_t Serial_GetRxData(void);

uint8_t Serial_ReadLine(char *line_buf, uint16_t max_len);

void HAL_USART1_RxCpltCallback(void);
void HAL_UART7_RxCpltCallback(void);

#endif
