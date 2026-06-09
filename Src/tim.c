#include "tim.h"
#include "main.h"
#include "system_context.h"

/* TIM14 句柄，负责驱动加热 PWM。 */
TIM_HandleTypeDef Tim14Handle;

/* 历史调试占空比定义，当前逻辑未使用，保留便于回溯旧参数。 */
#define  PULSE1_VALUE    25-1//(25-1)60% 0-L 40-H

/**
  * @brief  初始化 TIM14 PWM
  * @note   PWM 占空比初值来自 SystemCtx.power.Duty
  * @retval None
  */
void TIM14_Init(void)
{
	TIM_OC_InitTypeDef sConfig;
	Tim14Handle.Instance = TIM14;                                        // 选择 TIM14
  Tim14Handle.Init.Period            = 800 - 1;                        // 计数周期
  Tim14Handle.Init.Prescaler         = 10 - 1;                         // 预分频系数
  Tim14Handle.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;         // 定时器分频因子
  Tim14Handle.Init.CounterMode       = TIM_COUNTERMODE_UP;             // 向上计数
  Tim14Handle.Init.RepetitionCounter = 1 - 1;                         // 不重复计数
  Tim14Handle.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE; // 自动重装载寄存器无缓冲
  if(HAL_TIM_Base_Init(&Tim14Handle) != HAL_OK)                        // 基础时钟初始化
  {
    APP_ErrorHandler();
  }

	sConfig.OCMode = TIM_OCMODE_PWM1;
  sConfig.Pulse = SystemCtx.power.Duty; // 脉冲宽度
  sConfig.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfig.OCFastMode = TIM_OCFAST_DISABLE;
  HAL_TIM_PWM_ConfigChannel(&Tim14Handle, &sConfig, TIM_CHANNEL_1);
  HAL_TIM_PWM_Init(&Tim14Handle);
  HAL_TIM_PWM_Start(&Tim14Handle, TIM_CHANNEL_1);
}

/**
  * @brief  TIM14 MSP 初始化
  * @note   负责打开 TIM14 与 PA4 复用输出时钟
  * @param  htim 定时器句柄
  * @retval None
  */
void HAL_TIM_Base_MspInit(TIM_HandleTypeDef *htim)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  if(htim->Instance == TIM14)
  {
    __HAL_RCC_TIM14_CLK_ENABLE();  // TIM14 时钟使能
    __HAL_RCC_GPIOA_CLK_ENABLE();  // GPIOA 时钟使能

    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;   // 复用功能
    GPIO_InitStruct.Pull = GPIO_PULLUP;       // 上拉
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Pin = GPIO_PIN_4;         // GPIOA4 -> TIM14_CH1
    GPIO_InitStruct.Alternate = GPIO_AF4_TIM14;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  }
}

/**
  * @brief  设置 PWM 比较寄存器值
  * @param  TIMx 定时器寄存器基址
  * @param  Channel 定时器通道
  * @param  Duty 比较值
  * @retval None
  */
void PWM_SETPUSLE(TIM_TypeDef *TIMx,uint32_t Channel,uint32_t Duty)
{
	switch (Channel)
	{
		case TIM_CHANNEL_1:
			TIMx->CCR1 = Duty;
		break;
		case TIM_CHANNEL_2:
			TIMx->CCR2 = Duty;
		break;
		case TIM_CHANNEL_3:
			TIMx->CCR3 = Duty;
		break;
		case TIM_CHANNEL_4:
			TIMx->CCR4 = Duty;
		break;
	}
}
