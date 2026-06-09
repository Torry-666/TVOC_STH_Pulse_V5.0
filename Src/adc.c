/*******************************************************************************
 * ADC 采样、滤波与三通道轮询控制
 ******************************************************************************/

#include "adc.h"
#include "main.h"
#include "system_context.h"
#include <string.h>

static volatile uint8_t adc_sampling_busy = FALSE;

ADC_HandleTypeDef AdcHandle;

static ADC_MovingAverageFilter adc_avg_filters[ADC_AVG_CHANNEL_NUM];

static void ADC_ResetMovingAverage(void);
static uint32_t ADC_UpdateMovingAverage(ADC_MovingAverageFilter *filter, uint32_t sample);
static HAL_StatusTypeDef ADC_ReadSingleChannel(uint32_t channel,
                                               ADC_MovingAverageFilter *filter,
                                               volatile uint32_t *target);


/**
 * @brief ADC外设MSP初始化函数
 * @param hadc ADC句柄指针，指向要初始化的ADC外设句柄
 * @return 无返回值
 */
void HAL_ADC_MspInit(ADC_HandleTypeDef *hadc)
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};

	if(hadc->Instance != ADC1)
	{
		return;
	}

	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_ADC_CLK_ENABLE();

	/* PA0 为加热反馈输入，PA1 为传感器采样输入，PA6 为加热电压采样输入。 */
	GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_6;
	GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

	HAL_NVIC_SetPriority(ADC_COMP_IRQn, 0, 0);
	HAL_NVIC_EnableIRQ(ADC_COMP_IRQn);
}

void ADC_Init(void)
{
	memset(&SystemCtx.adc, 0, sizeof(SystemCtx.adc));
	memset(&AdcHandle, 0, sizeof(AdcHandle));
	SystemCtx.adc.should_sample_adc = TRUE;
	adc_sampling_busy = FALSE;

	__HAL_RCC_ADC_FORCE_RESET();
	__HAL_RCC_ADC_RELEASE_RESET();
	__HAL_RCC_ADC_CLK_ENABLE();

	AdcHandle.Instance = ADC1;
	AdcHandle.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV1;
	AdcHandle.Init.Resolution = ADC_RESOLUTION_12B;
	AdcHandle.Init.DataAlign = ADC_DATAALIGN_RIGHT;
	AdcHandle.Init.ScanConvMode = ADC_SCAN_DIRECTION_FORWARD;
	AdcHandle.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
	/* HAL 驱动明确要求 Start_IT 模式下不要打开 AutoWait。 */
	AdcHandle.Init.LowPowerAutoWait = DISABLE;
	AdcHandle.Init.ContinuousConvMode = DISABLE;
	AdcHandle.Init.DiscontinuousConvMode = DISABLE;
	AdcHandle.Init.ExternalTrigConv = ADC_SOFTWARE_START;
	AdcHandle.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
	AdcHandle.Init.DMAContinuousRequests = DISABLE;
	AdcHandle.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
	AdcHandle.Init.SamplingTimeCommon = ADC_SAMPLETIME_239CYCLES_5;
	if(HAL_ADC_Init(&AdcHandle) != HAL_OK)
	{
		APP_ErrorHandler();
	}

	/* 校准前只要求 ADC 处于关闭状态，当前初始化流程仍满足这个条件。 */
	if(HAL_ADCEx_Calibration_Start(&AdcHandle) != HAL_OK)
	{
		APP_ErrorHandler();
	}

	ADC_ResetMovingAverage();
}

uint8_t ADC_StartSoftwareSample(void)
{
	if((adc_sampling_busy == TRUE) || (SystemCtx.adc.data_ready == TRUE))
	{
		return FALSE;
	}

	adc_sampling_busy = TRUE;

	if(ADC_ReadSingleChannel(ADC_CHANNEL_6,
	                         &adc_avg_filters[ADC_AVG_HEATER_VOLT],
	                         &SystemCtx.adc.HeaterVolt) != HAL_OK)
	{
		adc_sampling_busy = FALSE;
		return FALSE;
	}

	if(ADC_ReadSingleChannel(ADC_CHANNEL_1,
	                         &adc_avg_filters[ADC_AVG_SENSOR],
	                         &SystemCtx.adc.SensorAD) != HAL_OK)
	{
		adc_sampling_busy = FALSE;
		return FALSE;
	}

	if(ADC_ReadSingleChannel(ADC_CHANNEL_0,
	                         &adc_avg_filters[ADC_AVG_HEATER_FEEDBACK],
	                         &SystemCtx.adc.HeaterFeedBack) != HAL_OK)
	{
		adc_sampling_busy = FALSE;
		return FALSE;
	}

	SystemCtx.adc.data_ready = TRUE;
	adc_sampling_busy = FALSE;

	return TRUE;
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
	UNUSED(hadc);
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
	if(hadc->Instance != ADC1)
	{
		return;
	}

	(void)HAL_ADC_Stop(hadc);
	adc_sampling_busy = FALSE;
}

static void ADC_ResetMovingAverage(void)
{
	memset(adc_avg_filters, 0, sizeof(adc_avg_filters));
}

static uint32_t ADC_UpdateMovingAverage(ADC_MovingAverageFilter *filter, uint32_t sample)
{
	if(filter->count < ADC_MOVING_AVG_WINDOW_SIZE)
	{
		filter->sum += sample;
		filter->count++;
	}
	else
	{
		filter->sum -= filter->window[filter->index];
		filter->sum += sample;
	}

	filter->window[filter->index] = (uint16_t)sample;
	filter->index++;
	if(filter->index >= ADC_MOVING_AVG_WINDOW_SIZE)
	{
		filter->index = 0U;
	}

	return (filter->sum + ((uint32_t)filter->count / 2U)) / filter->count;
}

static HAL_StatusTypeDef ADC_ReadSingleChannel(uint32_t channel,
                                               ADC_MovingAverageFilter *filter,
                                               volatile uint32_t *target)
{
	if((filter == NULL) || (target == NULL))
	{
		return HAL_ERROR;
	}

	AdcHandle.Instance->CHSELR = ADC_CHSELR_CHANNEL(channel);
	if(HAL_ADC_Start(&AdcHandle) != HAL_OK)
	{
		return HAL_ERROR;
	}

	if(HAL_ADC_PollForConversion(&AdcHandle, 5U) != HAL_OK)
	{
		(void)HAL_ADC_Stop(&AdcHandle);
		return HAL_ERROR;
	}

	*target = ADC_UpdateMovingAverage(filter, HAL_ADC_GetValue(&AdcHandle));
	(void)HAL_ADC_Stop(&AdcHandle);
	return HAL_OK;
}

void Find_MaxVal(uint32_t *Buffer, uint8_t Size, uint32_t *GetMaxVal)
{
	uint8_t count;

	if((Buffer == NULL) || (GetMaxVal == NULL) || (Size == 0U))
	{
		return;
	}

	*GetMaxVal = Buffer[0];
	for(count = 1U; count < Size; count++)
	{
		if(*GetMaxVal < Buffer[count])
		{
			*GetMaxVal = Buffer[count];
		}
	}
}

void Find_MinVal(uint32_t *Buffer, uint8_t Size, uint32_t *GetMinVal)
{
	uint8_t count;

	if((Buffer == NULL) || (GetMinVal == NULL) || (Size == 0U))
	{
		return;
	}

	*GetMinVal = Buffer[0];
	for(count = 1U; count < Size; count++)
	{
		if(*GetMinVal > Buffer[count])
		{
			*GetMinVal = Buffer[count];
		}
	}
}
