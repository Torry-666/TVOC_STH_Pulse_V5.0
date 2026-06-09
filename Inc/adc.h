#ifndef __ADC_H
#define __ADC_H

#ifdef __cplusplus
extern "C" {
#endif

#include "common.h"
#include "py32f0xx_hal.h"

/* ADC 滑动平均窗口大小。 */
#ifndef ADC_MOVING_AVG_WINDOW_SIZE
#define ADC_MOVING_AVG_WINDOW_SIZE 3U
#endif

#if (ADC_MOVING_AVG_WINDOW_SIZE < 1U)
#error "ADC_MOVING_AVG_WINDOW_SIZE must be at least 1"
#endif

#define buffsize ADC_MOVING_AVG_WINDOW_SIZE
#define Ref      100U
#define VREF     4096U
#define CONCLINE 10U

#define HeaterVolt_channel      1U
#define SensorAD_channel        2U
#define HeaterFeedBack_channel  3U

/* 加热控制模式。 */
typedef enum
{
	MODE_CONSTANT_POWER = 0,
	MODE_PULSE_HEATING
} HeatingMode;

/* ADC 各通道对应的滑动平均滤波槽位。 */
typedef enum
{
	ADC_AVG_HEATER_VOLT = 0,
	ADC_AVG_SENSOR,
	ADC_AVG_HEATER_FEEDBACK,
	ADC_AVG_CHANNEL_NUM
} ADC_MovingAverageChannel;

/* 单通道滑动平均滤波状态。 */
typedef struct
{
	uint16_t window[ADC_MOVING_AVG_WINDOW_SIZE];
	uint32_t sum;
	uint16_t index;
	uint16_t count;
} ADC_MovingAverageFilter;

/* 中断与任务层共享的 ADC 运行时数据。 */
typedef struct
{
	float MEMS_Res;
	float comp_MEMS_Res;
	float Adc;
	float VH;
	float Heaterfeedback;
	volatile uint32_t SensorAD;
	volatile uint32_t HeaterVolt;
	volatile uint32_t HeaterFeedBack;
	volatile uint8_t data_ready;
	uint8_t should_sample_adc;
} ADCContext;

extern ADC_HandleTypeDef AdcHandle;

void ADC_Init(void);
uint8_t ADC_StartSoftwareSample(void);
void Find_MaxVal(uint32_t *Buffer, uint8_t Size, uint32_t *GetMaxVal);
void Find_MinVal(uint32_t *Buffer, uint8_t Size, uint32_t *GetMinVal);

#ifdef __cplusplus
}
#endif

#endif /* __ADC_H */
