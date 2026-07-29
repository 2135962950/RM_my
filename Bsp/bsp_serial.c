#include "bsp_serial.h"
#include "usart.h"				// 包含HAL库的USART头文件，使用huart1句柄
#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>

// 新增：环形缓冲区

volatile uint8_t rx_buf[RX_BUF_SIZE];
volatile uint16_t rx_write_idx = 0;  // 中断写入位置
volatile uint16_t rx_read_idx  = 0;  // 主循环读取位置

volatile uint8_t Serial_RxData;
volatile uint8_t Serial_RxFlag;

void Serial_Init(void)
{
	Serial_RxData = 0;
	Serial_RxFlag = 0;
	HAL_UART_Receive_IT(&UARTPORT, (uint8_t *)&Serial_RxData, 1);
}

void Serial_SendByte(uint8_t Byte)
{
	HAL_UART_Transmit(&UARTPORT, &Byte, 1, SERIAL_TX_TIMEOUT_MS);
}

void Serial_SendArray(uint8_t *Array, uint16_t Length)
{
	HAL_UART_Transmit(&UARTPORT, Array, Length, SERIAL_TX_TIMEOUT_MS);
}

void Serial_SendString(char *String)
{
	HAL_UART_Transmit(&UARTPORT, (uint8_t *)String, strlen(String), SERIAL_TX_TIMEOUT_MS);
}

uint32_t Serial_Pow(uint32_t X, uint32_t Y)
{
	uint32_t Result = 1;
	while (Y --)
	{
		Result *= X;
	}
	return Result;
}

void Serial_SendNumber(uint32_t Number, uint8_t Length)
{
	uint8_t i;
	for (i = 0; i < Length; i ++)
	{
		Serial_SendByte(Number / Serial_Pow(10, Length - i - 1) % 10 + '0');
	}
}

int __io_putchar(int ch)
{
	Serial_SendByte(ch);
	return ch;
}

void Serial_Printf(char *format, ...)
{
	char String[100];
	va_list arg;
	va_start(arg, format);
	// vsprintf(String, format, arg);
	vsnprintf(String, sizeof(String), format, arg);  // ← 安全：限制最大 100 字节	va_end(arg);
	Serial_SendString(String);
}

uint8_t Serial_GetRxFlag(void)
{
	if (Serial_RxFlag == 1)
	{
		Serial_RxFlag = 0;
		return 1;
	}
	return 0;
}

uint8_t Serial_GetRxData(void)
{
	return Serial_RxData;
}

// 从环形缓冲区中读取一行（以 \n 或 \r 结束）
// 每次调用只读取一行，不消耗多余数据
uint8_t Serial_ReadLine(char *line_buf, uint16_t max_len)
{
    uint16_t i = 0;
    
    while (rx_read_idx != rx_write_idx) {
        uint8_t ch = rx_buf[rx_read_idx++ % RX_BUF_SIZE];
        
        if (ch == '\n' || ch == '\r') {
            line_buf[i] = '\0';   // 字符串结尾
            return 1;             // 成功读到一行
        } else {
            if (i < max_len - 1) {
                line_buf[i++] = ch;
            }
        }
    }
    return 0;  // 没有完整行
}


/*----------------------------------------已经在uart_bsp.c中重定义------------------------------------------------------*/
// // HAL库的USART中断回调函数
// // 当HAL_UART_Receive_IT接收完成一个字节后，会自动调用此回调
// void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
// {
// 	if (huart->Instance == UARTInstance)
// 	{
// 		// Serial_RxFlag = 1;

// 		Serial_RxData = 22;  // 临时：强制写一个固定值
//         Serial_RxFlag = 1;
		
// 		// 重新开启下一次接收中断
// 		HAL_UART_Receive_IT(&UARTPORT, &Serial_RxData, 1);
// 	}
// }

void HAL_USART1_RxCpltCallback(void)
{
    Serial_RxFlag = 1;
    rx_buf[rx_write_idx++ % RX_BUF_SIZE] = Serial_RxData;
    HAL_UART_Receive_IT(&UARTPORT, (uint8_t *)&Serial_RxData, 1);

}


void HAL_UART7_RxCpltCallback(void)
{
    // Serial_RxFlag = 1;
    // rx_buf[rx_write_idx++ % RX_BUF_SIZE] = Serial_RxData;
    // HAL_UART_Receive_IT(&UARTPORT, (uint8_t *)&Serial_RxData, 1);
}
