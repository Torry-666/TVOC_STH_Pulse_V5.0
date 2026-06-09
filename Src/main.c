/*******************************************************************************
 * main.c
 * 应用入口、硬件初始化与时间片调度主循环
 ******************************************************************************/

#include "main.h"
#include "task.h"
#include "power_control.h"
#include "flash.h"
#include "usart.h"
#include "i2c.h"
#include "tim.h"
#include "adc.h"

static void SystemClockConfig(void);
static void AppHardwareInit(void);

/**
  * @brief  应用入口
  * @retval int
  */
int main(void)
{
	SystemContext_Init();
	AppHardwareInit();
	Task_Init();

	while(1)
	{
		Task_Run();
	}
}

/**
  * @brief  初始化外设和应用模块
  * @param  None
  * @retval None
  */
static void AppHardwareInit(void)
{
	HAL_Init();
	SystemClockConfig();
//	__disable_irq();
	/* 先恢复运行参数，再初始化依赖这些参数的外设。 */
	PowerControl_Init();
	GetFlash(DataStarAddres);
//	__enable_irq();
//	EXTI_Init();
	// GPIO_Init();
	USART_Init();
	I2C_Init();
//	TXMS_ChooseInit();
//	IWDG_Init();
	TIM14_Init();
	HAL_Delay(500);
	ADC_Init();
}

/**
  * @brief  错误处理函数
  * @param  None
  * @retval None
  */
void APP_ErrorHandler(void)
{
	while(1)
	{
		__HAL_RCC_I2C_FORCE_RESET();
		__HAL_RCC_I2C_RELEASE_RESET();
		break;
	}
}

/**
  * @brief  配置系统时钟
  * @param  None
  * @retval None
  */
static void SystemClockConfig(void)
{
	RCC_OscInitTypeDef RCC_OscInitStruct = {0};
	RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

	RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
	RCC_OscInitStruct.HSIState = RCC_HSI_ON;
	RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
	RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_8MHz;
	RCC_OscInitStruct.HSEState = RCC_HSE_OFF;
	RCC_OscInitStruct.HSEFreq = RCC_HSE_16_32MHz;
	RCC_OscInitStruct.LSIState = RCC_LSI_OFF;

	if(HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
	{
		APP_ErrorHandler();
	}

	RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1;
	RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
	RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
	RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

	if(HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
	{
		APP_ErrorHandler();
	}
}

void system_Reset(void)
{
	/* 关中断后触发系统复位，避免复位过程中继续进入中断。 */
	__set_PRIMASK(1);
	NVIC_SystemReset();
}

#ifdef USE_FULL_ASSERT
/**
  * @brief  断言失败处理函数
  * @param  file 源文件名
  * @param  line 源文件行号
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
	(void)file;
	(void)line;
	while(1)
	{
	}
}
#endif /* USE_FULL_ASSERT */

/************************ (C) COPYRIGHT Puya *****END OF FILE******************/
