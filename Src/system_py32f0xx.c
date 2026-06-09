/**
  ******************************************************************************
  * @file    system_py32f0xx.c
  * @author  MCU Application Team
  * @brief   CMSIS Cortex-M0+ 设备系统源文件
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

#include "py32f0xx.h"

#if !defined(HSE_VALUE)
#define HSE_VALUE    24000000U    /*!< 外部晶振频率，单位 Hz */
#endif /* HSE_VALUE */

#if !defined(HSI_VALUE)
#define HSI_VALUE    8000000U     /*!< 内部高速时钟频率，单位 Hz */
#endif /* HSI_VALUE */

#if !defined(LSI_VALUE)
#define LSI_VALUE    32768U       /*!< LSI 频率，单位 Hz */
#endif /* LSI_VALUE */

#if !defined(LSE_VALUE)
#define LSE_VALUE    32768U       /*!< LSE 频率，单位 Hz */
#endif /* LSE_VALUE */

/* 杂项配置 ------------------------------------------------------------------*/
/*!< 如需把中断向量表搬移到内部 SRAM，可打开下面的宏定义。 */
/* #define FORBID_VECT_TAB_MIGRATION */
/* #define VECT_TAB_SRAM */
#define VECT_TAB_OFFSET  0x00 /*!< 向量表基地址偏移，必须是 0x100 的整数倍。 */

/*----------------------------------------------------------------------------
  时钟变量定义
 *----------------------------------------------------------------------------*/
/* SystemCoreClock 会在以下几种情况下更新：
   1. 调用 CMSIS 函数 SystemCoreClockUpdate()；
   2. 调用 HAL API 函数 HAL_RCC_GetHCLKFreq()；
   3. 每次调用 HAL_RCC_ClockConfig() 配置系统时钟后。
      注意：如果使用该函数配置系统时钟，则无需再调用前两种更新方式，
      因为 SystemCoreClock 会自动更新。
*/
uint32_t SystemCoreClock = HSI_VALUE;

const uint32_t AHBPrescTable[16] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 2, 3, 4, 6, 7, 8, 9};
const uint32_t APBPrescTable[8] =  {0, 0, 0, 0, 1, 2, 3, 4};
const uint32_t HSIFreqTable[8] = {4000000U, 8000000U, 16000000U, 22120000U, 24000000U, 4000000U, 4000000U, 4000000U};

/**
 * @brief  更新系统内核时钟变量
 * @param  none
 * @return none
 */
void SystemCoreClockUpdate(void)             /* 获取内核时钟频率 */
{
  uint32_t tmp;
  uint32_t hsidiv;
  uint32_t hsifs;

  /* 获取 SYSCLK 时钟源。 */
  switch (RCC->CFGR & RCC_CFGR_SWS)
  {
  case RCC_CFGR_SWS_0:  /* 系统时钟源为 HSE */
    SystemCoreClock = HSE_VALUE;
    break;

  case (RCC_CFGR_SWS_1 | RCC_CFGR_SWS_0):  /* 系统时钟源为 LSI */
    SystemCoreClock = LSI_VALUE;
    break;
#if defined(RCC_LSE_SUPPORT)
  case RCC_CFGR_SWS_2:  /* 系统时钟源为 LSE */
    SystemCoreClock = LSE_VALUE;
    break;
#endif /* RCC_LSE_SUPPORT */
#if defined(RCC_PLL_SUPPORT)
  case RCC_CFGR_SWS_1:  /* 系统时钟源为 PLL */
    if ((RCC->PLLCFGR & RCC_PLLCFGR_PLLSRC) == RCC_PLLCFGR_PLLSRC_HSI) /* PLL 输入源为 HSI */
    {
      hsifs = ((READ_BIT(RCC->ICSCR, RCC_ICSCR_HSI_FS)) >> RCC_ICSCR_HSI_FS_Pos);
      SystemCoreClock = 2 * (HSIFreqTable[hsifs]);
    }
    else   /* PLL 输入源为 HSE */
    {
      SystemCoreClock = 2 * HSE_VALUE;
    }
    break;
#endif /* RCC_PLL_SUPPORT */
  case 0x00000000U:  /* 系统时钟源为 HSI */
  default:
    hsifs = ((READ_BIT(RCC->ICSCR, RCC_ICSCR_HSI_FS)) >> RCC_ICSCR_HSI_FS_Pos);
    hsidiv = (1UL << ((READ_BIT(RCC->CR, RCC_CR_HSIDIV)) >> RCC_CR_HSIDIV_Pos));
    SystemCoreClock = (HSIFreqTable[hsifs] / hsidiv);
    break;
  }

  /* 计算 HCLK 时钟频率。 */
  tmp = AHBPrescTable[((RCC->CFGR & RCC_CFGR_HPRE) >> RCC_CFGR_HPRE_Pos)];
  SystemCoreClock >>= tmp;
}

/**
 * @brief  配置微控制器系统并完成基础初始化
 * @param  none
 * @return none
 */
void SystemInit(void)
{
  /* 默认把 HSI 配置为 8MHz。 */
  RCC->ICSCR = (RCC->ICSCR & 0xFFFF0000) | (0x1 << 13) | *(uint32_t *)(0x1fff0f04);

  /* 配置向量表基地址与偏移。 */
#ifdef VECT_TAB_SRAM
  SCB->VTOR = SRAM_BASE | VECT_TAB_OFFSET; /* 向量表重定位到内部 SRAM */
#else
  SCB->VTOR = FLASH_BASE | VECT_TAB_OFFSET; /* 向量表重定位到内部 FLASH */
#endif /* VECT_TAB_SRAM */
}

#ifndef FORBID_VECT_TAB_MIGRATION
#ifndef VECT_TAB_SRAM
#if (defined (__CC_ARM)) || (defined (__ARMCC_VERSION) && (__ARMCC_VERSION >= 6010050))
extern int32_t $Super$$main(void);
uint32_t VECT_SRAM_TAB[48]__attribute__((section(".ARM.__at_0x20000000")));

/**
 * @brief  重新定义 main 函数，用于搬移向量表
 * @param  none
 * @return int
 */
int $Sub$$main(void)
{
  uint8_t i;
  uint32_t *pFmcVect = (uint32_t *)(FLASH_BASE | VECT_TAB_OFFSET);
  for (i = 0; i < 48; i++)
  {
    VECT_SRAM_TAB[i] = pFmcVect[i];
  }

  SCB->VTOR = SRAM_BASE;

  $Super$$main();
  return 0;
}
#elif defined(__ICCARM__)
extern int32_t main(void);
/* __low_level_init 会被 IAR 的 cstartup 自动调用。 */
extern void __iar_data_init3(void);
uint32_t VECT_SRAM_TAB[48] @SRAM_BASE;
int __low_level_init(void)
{
  uint8_t i;
  uint32_t *pFmcVect = (uint32_t *)(FLASH_BASE | VECT_TAB_OFFSET);
  /* 调用 IAR 的数据拷贝初始化函数。 */
  __iar_data_init3();

  for (i = 0; i < 48; i++)
  {
    VECT_SRAM_TAB[i] = pFmcVect[i];
  }

  SCB->VTOR = SRAM_BASE;

  main();
  return 0;
}
#endif /* __ICCARM__ */
#endif /* VECT_TAB_SRAM */
#endif /* FORBID_VECT_TAB_MIGRATION */

/************************ (C) COPYRIGHT Puya *****END OF FILE******************/
