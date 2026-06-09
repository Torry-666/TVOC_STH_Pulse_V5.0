/**
  ******************************************************************************
  * @file    py32f0xx_it.c
  * @author  MCU Application Team
  * @brief   中断服务程序
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) Puya Semiconductor Co.
  * All rights reserved.</center></h2>
  *
  * <h2><center>&copy; Copyright (c) 2016 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */

/* 头文件 --------------------------------------------------------------------*/
#include "py32f0xx_it.h"
#include "task.h"
#include "usart.h"
#include "i2c.h"
#include "adc.h"
#include "tim.h"
#include "exti.h"

/* 私有头文件 ----------------------------------------------------------------*/
/* 私有类型 ------------------------------------------------------------------*/
/* 私有宏定义 ----------------------------------------------------------------*/
/* 私有宏 --------------------------------------------------------------------*/
/* 私有变量 ------------------------------------------------------------------*/
/* 私有函数声明 --------------------------------------------------------------*/
/* 私有用户代码 --------------------------------------------------------------*/
/* 外部变量 ------------------------------------------------------------------*/

/******************************************************************************/
/*            Cortex-M0+ 内核异常与系统中断处理函数                          */
/******************************************************************************/
/**
  * @brief  不可屏蔽中断处理函数
  */
void NMI_Handler(void)
{
}

/**
  * @brief  硬件错误中断处理函数
  */
void HardFault_Handler(void)
{
  while (1)
  {

  }
}

/**
  * @brief  SVC 系统服务调用中断处理函数
  */
void SVC_Handler(void)
{
}

/**
  * @brief  PendSV 中断处理函数
  */
void PendSV_Handler(void)
{
}

/**
  * @brief  SysTick 定时中断处理函数
  */
void SysTick_Handler(void)
{
  HAL_IncTick();

	AppSysTickHook();
	HAL_SYSTICK_IRQHandler();
}

/******************************************************************************/
/*                     PY32F0xx 外设中断处理函数                             */
/*                下面列出当前工程使用到的外设中断入口                        */
/******************************************************************************/
/**
  * @brief  USART1 中断处理函数
  */
void USART1_IRQHandler(void)
{
  HAL_UART_IRQHandler(&UartHandle);
}

void I2C1_IRQHandler(void)
{
  HAL_I2C_EV_IRQHandler(&I2cHandle);
	HAL_I2C_ER_IRQHandler(&I2cHandle);
}

void ADC_COMP_IRQHandler(void)
{
  HAL_ADC_IRQHandler(&AdcHandle);
}

void EXTI4_15_IRQHandler(void)
{
  HAL_GPIO_EXTI_IRQHandler(TXMS_PIN);
}

void TIM14_IRQHandler(void)
{
	HAL_TIM_IRQHandler(&Tim14Handle);
}

void DMA1_Channel1_IRQHandler(void)
{
  HAL_DMA_IRQHandler(UartHandle.hdmarx);
}

void DMA1_Channel2_3_IRQHandler(void)
{
  HAL_DMA_IRQHandler(UartHandle.hdmarx);
}
/************************ (C) COPYRIGHT Puya *****END OF FILE******************/
