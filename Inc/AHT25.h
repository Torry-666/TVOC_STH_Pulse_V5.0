#ifndef _AHT25_H_
#define _AHT25_H_

#ifdef __cplusplus
extern "C" {
#endif

/* AHT25 温湿度采集与补偿接口。 */
#include "common.h"

/* AHT25 I2C 地址和采样周期。 */
#define AHT25_Addre      0x70
#define AHT25_CollTime   1000

/* 温湿度运行时数据，包含原始值、补偿值与采样节拍。 */
typedef struct
{
	float temp;                /* 原始温度，单位摄氏度 */
	float humi;                /* 原始湿度，单位 %RH */
	float tempcomp;            /* 温度补偿结果 */
	float humicomp;            /* 湿度补偿结果 */
	uint8_t stage;             /* 预留状态位 */
	uint8_t aht25_flag;        /* 允许下一次采样的标志 */
	uint32_t aht25_time_count; /* 距离下次采样的剩余时间，单位 ms */
} THContext;

/* 初始化 AHT25 并检查校准状态。 */
uint8_t AHT25_Init(void);
/* 复位指定寄存器。 */
uint8_t Reset_REG(uint8_t Addr);
/* 触发一次测量。 */
uint8_t TrigMeas(void);
/* 读取一次完整测量数据帧。 */
uint8_t ReaadAHT25Data(uint8_t *Buffer);
/* 获取气室温湿度并更新补偿结果。 */
uint8_t GetAirCavityTempHumi(void);
/* 计算 AHT25 使用的 CRC8/MAXIM 校验值。 */
uint8_t Calc_CRC8(uint8_t *message, uint8_t Num);
/* 校验 AHT25 数据帧。 */
uint8_t AHT25DataCheack(uint8_t *Data);
/* I2C 异常累计处理。 */
void I2C_Error_Handler(void);
/* 尝试恢复 AHT25 通信。 */
uint8_t AHT25_Recovery(void);

#ifdef __cplusplus
}
#endif

#endif /* _AHT25_H_ */
