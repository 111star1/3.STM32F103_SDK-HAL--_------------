#include "user_uart.h"

extern UART_HandleTypeDef huart3;

uint8_t usart1SendBuf[USART_SEND_BUF_SIZE + 1];
uint8_t usart1RecvBuf[USART_RECV_BUF_SIZE + 1];
RingBufferTypeDef usart1SendRingBuf;
RingBufferTypeDef usart1RecvRingBuf;
Usart_DataTypeDef FSUS_usart1;
uint8_t rc1;

/*
 * 初始化舵机串口。
 * 这里会完成三件事：
 * 1. 初始化发送缓冲区
 * 2. 初始化接收缓冲区
 * 3. 打开串口接收中断
 */
void User_Uart_Init(UART_HandleTypeDef *huartx)
{
    RingBuffer_Init(&usart1SendRingBuf, USART_SEND_BUF_SIZE, usart1SendBuf);
    RingBuffer_Init(&usart1RecvRingBuf, USART_RECV_BUF_SIZE, usart1RecvBuf);

    FSUS_usart1.recvBuf = &usart1RecvRingBuf;
    FSUS_usart1.sendBuf = &usart1SendRingBuf;
    FSUS_usart1.huartX = huartx;

    HAL_UART_Receive_IT(FSUS_usart1.huartX, (uint8_t *)&rc1, 1);
}

/*
 * 把软件发送缓冲区里剩余的数据全部发出去。
 * 当前项目里一般直接发，这个函数主要保留给需要缓冲发送的场景。
 */
void Usart_SendAll(Usart_DataTypeDef *usart)
{
    uint8_t value;

    while (RingBuffer_GetByteUsed(usart->sendBuf))
    {
        value = RingBuffer_Pop(usart->sendBuf);
        HAL_UART_Transmit(usart->huartX, &value, 1, 1);
    }
}

/*
 * 串口接收完成回调。
 * 这里现在只处理舵机串口。
 * 摄像头串口已经改成 USART3 的 DMA + 空闲中断方式，
 * 不再走这个单字节接收回调。
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    uint8_t ucTemp;

    if (huart->Instance == FSUS_usart1.huartX->Instance)
    {
        ucTemp = rc1;
        RingBuffer_Push(FSUS_usart1.recvBuf, ucTemp);
        HAL_UART_Receive_IT(FSUS_usart1.huartX, (uint8_t *)&rc1, 1);
    }
}
