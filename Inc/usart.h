#ifndef __USART_H
#define __USART_H

#ifdef __cplusplus
extern "C" {
#endif

/* USART1 与 Modbus RTU 串口底层接口。 */
#include "py32f0xx_hal.h"

/* 串口缓冲区与旧协议状态定义。 */
#define BUFFERSIZE 50
#define UART_RevIdle  0        // 串口接收空闲
#define UART_RevBusy  1        // 串口接收忙
#define UART_RevEnd   2        // 串口接收结束

#define UART_RevDataStat 0     // 串口接收数据开始
#define UART_RevDataStop 1     // 串口接收数据结束
#define UART_TxTimer 10
#define UARTTimerCount 6       // 帧接收超时计数

// typedef struct
// {
// 	uint8_t RevStat;       // 接收状态
// 	uint8_t RevTimerOut;   // 接帧超时
// 	uint8_t TranTimerOut;  // 发帧超时
// 	uint8_t RevDataFlg;    // 数据接收标志位
// 	uint8_t RXBuffer[BUFFERSIZE];
// 	uint8_t ARxbuffer;
// 	uint8_t Uart1_Rx_Cnt;
// }struct_data1;
// extern struct_data1 UART1;

extern UART_HandleTypeDef UartHandle;

/* 初始化 USART1 与 DMA 接收链路。 */
void USART_Init(void);
/* 以异步队列方式发送一帧串口数据，避免多个模块直接抢占发送状态。 */
uint8_t USART_QueueTransmit(const uint8_t *data, uint16_t length);
/* 轮询处理旧版私有串口协议。 */
void USART_LegacyProtocolPoll(void);
/* 按旧版私有协议格式发送当前气体数据。 */
void Gas_Data(float eco2, float ech2o, float tvoc, float tempcomp, float humicomp);

// #if 0
// /* 旧私有串口协议辅助函数，迁移到 Modbus 后暂不启用。 */
// void UARTRxDisable(void);
// void UARTRxEnable(void);
// void WaitTX1End(void);
// void WaitRX1End(void);
// void DataCheckEnd(void);
// #endif

#ifdef __cplusplus
}
#endif

#endif /* __USART_H */
