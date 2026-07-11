/**
 * ============================================================
 * @file    uart_bsp.c
 * @brief   SBUS/DBUS 遥控器数据接收与解析
 * 
 * 本文件实现了通过 UART5 + DMA + 空闲中断 接收 SBUS 协议
 * 遥控器数据，并解析为结构体供主程序使用的完整流程。
 * ============================================================
 */

#include "uart_bsp.h"
#include "string.h"

/* ======================== SBUS 协议常量 ======================== */

/**
 * SBUS 帧头标志
 * 每帧数据的第 0 个字节必须为 0x0F，否则视为无效帧
 */
#define SBUS_HEAD 0X0F

/**
 * SBUS 帧尾标志
 * 每帧数据的第 24 个字节必须为 0x00，否则视为无效帧
 */
#define SBUS_END 0X00

/* ======================== 全局变量 ======================== */

/**
 * 原始接收缓冲区
 * 通过 DMA 从 UART5 接收到的 SBUS 原始 25 字节数据存放在这里
 */
uint8_t rx_buff[BUFF_SIZE];

/**
 * 解析后的遥控器数据
 * sbus_frame_parse() 函数将 rx_buff 中的原始数据解析后存入此结构体
 * 主程序可以直接读取此结构体获取遥控器各通道的值
 */
remoter_t remoter;

/* ======================== SBUS 数据帧解析 ======================== */

/**
 * @brief  解析 SBUS 协议的一帧数据
 * 
 * SBUS 协议将 16 个通道的数据紧凑地打包在 22 个字节中，
 * 每个通道占用 11 位（bit），值范围 0~2047。
 * 
 * 数据排列方式（以字节为单位）：
 * 
 *   字节索引:  0     1     2     3     4     5     6     7     8     9     10    11    12    13    14 ... 22    23    24
 *            +-----+-----+-----+-----+-----+-----+-----+-----+-----+-----+-----+-----+-----+-----+-----+-----+-----+-----+
 *            |0x0F | ch0  | ch1  | ch2  | ch3  | ch4  | ch5  | ch6  | ch7  | ch8  | ch9  | ...  | 状态 |0x00 |
 *            |帧头  |<-- 22 字节存放 16 个通道，每个通道 11 位 -->|      |      |      |      |      | 标志 |帧尾 |
 *            +-----+-----+-----+-----+-----+-----+-----+-----+-----+-----+-----+-----+-----+-----+-----+-----+-----+-----+
 * 
 * 每个通道 11 位跨字节排列示例（以 ch0 和 ch1 为例）：
 * 
 *   buf[1] (8位)    buf[2] (8位)
 *   +-+-+-+-+-+-+-+-+ +-+-+-+-+-+-+-+-+
 *   | | | | | | | | | | | | | | | | | |
 *   +-+-+-+-+-+-+-+-+ +-+-+-+-+-+-+-+-+
 *    ch0[7:0] (低8位)   ch0[10:8] (高3位)  ← ch0 占 11 位
 *                        ch1[7:5] (高3位)   ← ch1 从 buf[2] 的高 3 位开始
 * 
 * 解析方法：通过移位（<<）和按位或（|）将分散的位组合起来，
 * 再用 0x07FF（二进制 0111 1111 1111）掩码取低 11 位。
 * 
 * @param remoter  指向遥控器数据结构体的指针，解析结果存入此处
 * @param buf      指向原始 25 字节 SBUS 数据帧的指针
 */
void sbus_frame_parse(remoter_t *remoter, uint8_t *buf)
{
    /* ---- 帧头帧尾校验 ---- */
    /* 如果帧头不是 0x0F 或帧尾不是 0x00，说明数据无效，直接返回 */
    if ((buf[0] != SBUS_HEAD) || (buf[24] != SBUS_END))
        return;

    /* ---- 连接状态检测 ---- */
    /**
     * buf[23] 的第 3、4 位表示遥控器连接状态：
     *   0x0C（二进制 0000 1100）= 信号丢失（断开）
     *   其他值 = 信号正常（连接）
     */
    if (buf[23] == 0x0C)
        remoter->online = 0;    /* 遥控器断开 */
    else
        remoter->online = 1;    /* 遥控器已连接 */

    /* ---- 解析 10 个 SBUS 通道数据（每个通道 11 位）---- */

    /**
     * 通道 0 (ch0)：分布在 buf[1] 和 buf[2]
     *   buf[1] 提供低 8 位，buf[2] 左移 8 位后提供高 3 位
     *   组合后 & 0x07FF 取低 11 位
     */
    remoter->rc.ch[0] = ((buf[1] | buf[2] << 8) & 0x07FF);

    /**
     * 通道 1 (ch1)：分布在 buf[2] 和 buf[3]
     *   buf[2] >> 3 取高 5 位作为低 5 位
     *   buf[3] << 5 提供高 6 位
     */
    remoter->rc.ch[1] = ((buf[2] >> 3 | buf[3] << 5) & 0x07FF);

    /**
     * 通道 2 (ch2)：分布在 buf[3]、buf[4]、buf[5]（跨 3 个字节）
     *   buf[3] >> 6 取高 2 位作为最低 2 位
     *   buf[4] << 2 提供中间 8 位
     *   buf[5] << 10 提供最高 1 位
     */
    remoter->rc.ch[2] = ((buf[3] >> 6 | buf[4] << 2 | buf[5] << 10) & 0x07FF);

    /**
     * 通道 3 (ch3)：分布在 buf[5] 和 buf[6]
     *   buf[5] >> 1 取高 7 位作为低 7 位
     *   buf[6] << 7 提供高 4 位
     */
    remoter->rc.ch[3] = ((buf[5] >> 1 | buf[6] << 7) & 0x07FF);

    /**
     * 通道 4 (ch4)：分布在 buf[6] 和 buf[7]
     *   buf[6] >> 4 取高 4 位作为低 4 位
     *   buf[7] << 4 提供高 7 位
     */
    remoter->rc.ch[4] = ((buf[6] >> 4 | buf[7] << 4) & 0x07FF);

    /**
     * 通道 5 (ch5)：分布在 buf[7]、buf[8]、buf[9]（跨 3 个字节）
     *   buf[7] >> 7 取最高 1 位作为最低位
     *   buf[8] << 1 提供中间 8 位
     *   buf[9] << 9 提供高 2 位
     */
    remoter->rc.ch[5] = ((buf[7] >> 7 | buf[8] << 1 | buf[9] << 9) & 0x07FF);

    /**
     * 通道 6 (ch6)：分布在 buf[9] 和 buf[10]
     *   buf[9] >> 2 取高 6 位作为低 6 位
     *   buf[10] << 6 提供高 5 位
     */
    remoter->rc.ch[6] = ((buf[9] >> 2 | buf[10] << 6) & 0x07FF);

    /**
     * 通道 7 (ch7)：分布在 buf[10] 和 buf[11]
     *   buf[10] >> 5 取高 3 位作为低 3 位
     *   buf[11] << 3 提供高 8 位
     */
    remoter->rc.ch[7] = ((buf[10] >> 5 | buf[11] << 3) & 0x07FF);

    /**
     * 通道 8 (ch8)：分布在 buf[12] 和 buf[13]
     *   注意：buf[12] 和 buf[13] 是 SBUS 协议中第 9、10 个数据字节
     *   buf[12] 提供低 8 位，buf[13] 左移 8 位后提供高 3 位
     */
    remoter->rc.ch[8] = ((buf[12] | buf[13] << 8) & 0x07FF);

    /**
     * 通道 9 (ch9)：分布在 buf[13] 和 buf[14]
     *   buf[13] >> 3 取高 5 位作为低 5 位
     *   buf[14] << 5 提供高 6 位
     */
    remoter->rc.ch[9] = ((buf[13] >> 3 | buf[14] << 5) & 0x07FF);
}

/* ======================== UART 接收回调函数 ======================== */

/**
 * @brief  UART 扩展接收事件回调函数（空闲中断回调）
 * 
 * 当使用 HAL_UARTEx_ReceiveToIdle_DMA() 启动接收后，
 * 每收到一帧数据（UART 总线空闲时），此函数会被自动调用。
 * 
 * 这是 STM32H7 HAL 库的弱函数（__weak），
 * 我们在本文件中重新实现了它，覆盖默认的空实现。
 * 
 * 触发条件：
 *   1. DMA 接收到了指定长度的数据
 *   2. UART 总线检测到空闲状态（Idle Line）
 * 
 * @param huart  触发回调的 UART 句柄指针
 * @param Size   本次接收到的数据字节数
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef * huart, uint16_t Size)
{
    /* 判断是哪个 UART 触发了回调 */
    if(huart->Instance == UART5)
    {
        /**
         * 检查接收到的数据长度是否在合理范围内
         * 正常情况下 SBUS 一帧就是 25 字节
         */
        if (Size <= BUFF_SIZE)
        {
            /**
             * 【关键】重新启动 DMA 接收，准备接收下一帧数据
             * 
             * 因为 DMA 配置为 NORMAL 模式（单次传输模式），
             * 每次接收完成后 DMA 就停止了，需要手动重新启动。
             * 
             * 这里在解析之前就重启 DMA，可以最大程度避免丢帧。
             */
            HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff, BUFF_SIZE);

            /* 解析刚收到的 SBUS 数据帧，结果存入全局变量 remoter */
            sbus_frame_parse(&remoter, rx_buff);

            /**
             * 注意：memset 被注释掉了
             * 因为每次解析前都会校验帧头帧尾，不清零也没关系
             * 不清零还能保留上一帧的数据，便于调试
             */
            // memset(rx_buff, 0, BUFF_SIZE);
        }
        else
        {
            /**
             * 接收数据长度异常（大于 BUFF_SIZE）
             * 可能是通信错误导致的数据错位
             * 重启 DMA 并清空缓冲区，重新开始接收
             */
            HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff, BUFF_SIZE);
            memset(rx_buff, 0, BUFF_SIZE);
        }
    }
}

/* ======================== UART 错误回调函数 ======================== */

/**
 * @brief  UART 错误回调函数
 * 
 * 当 UART 通信发生错误（如帧错误、噪声错误、溢出错误等）时，
 * HAL 库会自动调用此函数。
 * 
 * @param huart  发生错误的 UART 句柄指针
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef * huart)
{
    // if(huart->Instance == UART5)
    // {
    //     /**
    //      * 发生错误后，DMA 接收可能已经停止，
    //      * 需要重新启动 DMA 接收并清空缓冲区，恢复正常的接收状态
    //      */
    //     HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff, BUFF_SIZE);
    //     memset(rx_buff, 0, BUFF_SIZE);
    // }
    if(huart->Instance == UART5)
    {
        // 1. 先中止当前传输（会清除错误标志）
        HAL_UART_Abort(&huart5);
        
        // 2. 清除接收缓冲区
        memset(rx_buff, 0, BUFF_SIZE);
        
        // 3. 等待一段时间（防止频繁重启）
        HAL_Delay(1);
        
        // 4. 重新启动 DMA 接收
        HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff, BUFF_SIZE);
    }
}
