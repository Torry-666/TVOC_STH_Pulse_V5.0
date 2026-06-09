/**
  ******************************************************************************
  * @file    py32f0xx_it.h
  * @author  MCU Application Team
  * @brief   中断处理函数头文件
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

/* 防止递归包含 ---------------------------------------------------------------*/
#ifndef __PY32F0XX_IT_H
#define __PY32F0XX_IT_H

#ifdef __cplusplus
 extern "C" {
#endif

/* 私有配置 ------------------------------------------------------------------*/
#define clk_count 999
#define minute    1000*120

/* 对外类型 ------------------------------------------------------------------*/
/* 对外常量 ------------------------------------------------------------------*/
/* 对外宏 --------------------------------------------------------------------*/
/* 对外函数声明 --------------------------------------------------------------*/
void NMI_Handler(void);
void HardFault_Handler(void);
void SVC_Handler(void);
void PendSV_Handler(void);
void SysTick_Handler(void);

void USART1_IRQHandler(void);
void USART2_IRQHandler(void);
void DMA1_Channel1_IRQHandler(void);

void TIM14_IRQHandler(void);
#ifdef __cplusplus
}
#endif

#endif /* __PY32F0XX_IT_H */

/************************ (C) COPYRIGHT Puya *****END OF FILE******************/
