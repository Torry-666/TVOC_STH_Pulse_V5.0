/**
  ******************************************************************************
  * @file    py32f0xx_hal_conf.h
  * @author  MCU Application Team
  * @brief   HAL 配置文件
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
#ifndef __PY32F0xx_HAL_CONF_H
#define __PY32F0xx_HAL_CONF_H

#ifdef __cplusplus
 extern "C" {
#endif

/* 对外类型 ------------------------------------------------------------------*/
/* 对外常量 ------------------------------------------------------------------*/

/* ########################## 模块选择 ###################################### */
/**
  * @brief  HAL 驱动中启用的模块列表
  */
#define HAL_MODULE_ENABLED
#define HAL_RCC_MODULE_ENABLED
#define HAL_ADC_MODULE_ENABLED
/* #define HAL_CRC_MODULE_ENABLED */
/* #define HAL_COMP_MODULE_ENABLED */
#define HAL_FLASH_MODULE_ENABLED
#define HAL_GPIO_MODULE_ENABLED
#define HAL_IWDG_MODULE_ENABLED
/* #define HAL_WWDG_MODULE_ENABLED */
#define HAL_TIM_MODULE_ENABLED
#define HAL_DMA_MODULE_ENABLED
#define HAL_LPTIM_MODULE_ENABLED
#define HAL_PWR_MODULE_ENABLED
#define HAL_I2C_MODULE_ENABLED
#define HAL_UART_MODULE_ENABLED
/* #define HAL_SPI_MODULE_ENABLED */
/* #define HAL_RTC_MODULE_ENABLED */
/* #define HAL_LED_MODULE_ENABLED */
#define HAL_EXTI_MODULE_ENABLED
#define HAL_CORTEX_MODULE_ENABLED

/* ########################## 时钟参数适配 ##################################*/

#if !defined(HSI_VALUE)
  #define HSI_VALUE    ((uint32_t)8000000)  /*!< 内部高速时钟频率，单位 Hz */
#endif /* HSI_VALUE */

/**
  * @brief  配置应用中使用的外部高速时钟 HSE 数值
  *         RCC HAL 模块会使用该值计算系统频率
  */
#if !defined(HSE_VALUE)
  #define HSE_VALUE    ((uint32_t)24000000) /*!< 外部高速时钟频率，单位 Hz */
#endif /* HSE_VALUE */

#if !defined(HSE_STARTUP_TIMEOUT)
  #define HSE_STARTUP_TIMEOUT    ((uint32_t)200)   /*!< HSE 启动超时，单位 ms */
#endif /* HSE_STARTUP_TIMEOUT */

/**
  * @brief  内部低速时钟 LSI 的典型频率
  */
#if !defined(LSI_VALUE)
 #define LSI_VALUE    ((uint32_t)32768)    /*!< LSI 典型频率，单位 Hz */
#endif /* LSI_VALUE */                     /*!< 实际值会随电压和温度变化而变化 */

#if defined(RCC_LSE_SUPPORT)
/**
  * @brief  配置应用中使用的外部低速时钟 LSE 数值
  *         RCC HAL 模块会使用该值计算系统频率
  */
#if !defined(LSE_VALUE)
  #define LSE_VALUE    ((uint32_t)32768) /*!< 外部低速时钟频率，单位 Hz */
#endif /* LSE_VALUE */

#if !defined(LSE_STARTUP_TIMEOUT)
  #define LSE_STARTUP_TIMEOUT    ((uint32_t)5000)   /*!< LSE 启动超时，单位 ms */
#endif /* LSE_STARTUP_TIMEOUT */
#endif

/* 提示：如果需要针对不同工程使用不同的 HSE 值，
   可在工具链预处理宏中定义，而不必每次修改本文件。 */

/* ########################### 系统配置 ##################################### */
/**
  * @brief  HAL 系统配置区
  */
#define  VDD_VALUE                    ((uint32_t)3300) /*!< VDD 电压，单位 mV */
#define  PRIORITY_HIGHEST             0
#define  PRIORITY_HIGH                1
#define  PRIORITY_LOW                 2
#define  PRIORITY_LOWEST              3
#define  TICK_INT_PRIORITY            ((uint32_t)PRIORITY_LOWEST) /*!< tick 中断优先级，默认最低 */
#define  USE_RTOS                     0
#define  PREFETCH_ENABLE              0

/* ########################## 断言配置 ###################################### */
/**
  * @brief  如需展开 assert_param 宏，请取消下面这行注释
  *         展开后 HAL 驱动会执行参数检查
  */
/* #define USE_FULL_ASSERT    1U */

/* 头文件 --------------------------------------------------------------------*/
/**
  * @brief  引入各个模块对应的头文件
  */

#ifdef HAL_MODULE_ENABLED
 #include "py32f0xx_hal.h"
#endif /* HAL_MODULE_ENABLED */

#ifdef HAL_RCC_MODULE_ENABLED
 #include "py32f0xx_hal_rcc.h"
#endif /* HAL_RCC_MODULE_ENABLED */

#ifdef HAL_EXTI_MODULE_ENABLED
 #include "py32f0xx_hal_exti.h"
#endif /* HAL_EXTI_MODULE_ENABLED */

#ifdef HAL_GPIO_MODULE_ENABLED
 #include "py32f0xx_hal_gpio.h"
#endif /* HAL_GPIO_MODULE_ENABLED */

#ifdef HAL_CORTEX_MODULE_ENABLED
 #include "py32f0xx_hal_cortex.h"
#endif /* HAL_CORTEX_MODULE_ENABLED */

#ifdef HAL_DMA_MODULE_ENABLED
  #include "py32f0xx_hal_dma.h"
#endif /* HAL_DMA_MODULE_ENABLED */

#ifdef HAL_ADC_MODULE_ENABLED
 #include "py32f0xx_hal_adc.h"
#endif /* HAL_ADC_MODULE_ENABLED */

#ifdef HAL_CRC_MODULE_ENABLED
 #include "py32f0xx_hal_crc.h"
#endif /* HAL_CRC_MODULE_ENABLED */

#ifdef HAL_COMP_MODULE_ENABLED
#include "py32f0xx_hal_comp.h"
#endif /* HAL_COMP_MODULE_ENABLED */

#ifdef HAL_FLASH_MODULE_ENABLED
 #include "py32f0xx_hal_flash.h"
#endif /* HAL_FLASH_MODULE_ENABLED */

#ifdef HAL_I2C_MODULE_ENABLED
 #include "py32f0xx_hal_i2c.h"
#endif /* HAL_I2C_MODULE_ENABLED */

#ifdef HAL_IWDG_MODULE_ENABLED
 #include "py32f0xx_hal_iwdg.h"
#endif /* HAL_IWDG_MODULE_ENABLED */

#ifdef HAL_PWR_MODULE_ENABLED
 #include "py32f0xx_hal_pwr.h"
#endif /* HAL_PWR_MODULE_ENABLED */

#ifdef HAL_RTC_MODULE_ENABLED
 #include "py32f0xx_hal_rtc.h"
#endif /* HAL_RTC_MODULE_ENABLED */

#ifdef HAL_SPI_MODULE_ENABLED
 #include "py32f0xx_hal_spi.h"
#endif /* HAL_SPI_MODULE_ENABLED */

#ifdef HAL_TIM_MODULE_ENABLED
 #include "py32f0xx_hal_tim.h"
#endif /* HAL_TIM_MODULE_ENABLED */

#ifdef HAL_LPTIM_MODULE_ENABLED
 #include "py32f0xx_hal_lptim.h"
#endif /* HAL_LPTIM_MODULE_ENABLED */

#ifdef HAL_UART_MODULE_ENABLED
 #include "py32f0xx_hal_uart.h"
#endif /* HAL_UART_MODULE_ENABLED */

#ifdef HAL_WWDG_MODULE_ENABLED
 #include "py32f0xx_hal_wwdg.h"
#endif /* HAL_WWDG_MODULE_ENABLED */

#ifdef HAL_USART_MODULE_ENABLED
 #include "py32f0xx_hal_usart.h"
#endif /* HAL_USART_MODULE_ENABLED */

/* 对外宏 --------------------------------------------------------------------*/
#ifdef  USE_FULL_ASSERT
/**
  * @brief  assert_param 宏用于函数参数检查
  * @param  expr 若 expr 为假，则调用 assert_failed()
  *         该函数会报告失败位置的源文件名与行号
  *         若 expr 为真，则不返回任何值
  * @retval None
  */
  #define assert_param(expr) ((expr) ? (void)0U : assert_failed((uint8_t *)__FILE__, __LINE__))
/* 对外函数声明 --------------------------------------------------------------*/
  void assert_failed(uint8_t* file, uint32_t line);
#else
  #define assert_param(expr) ((void)0U)
#endif /* USE_FULL_ASSERT */

#ifdef __cplusplus
}
#endif

#endif /* __PY32F0xx_HAL_CONF_H */

/************************ (C) COPYRIGHT Puya *****END OF FILE******************/
