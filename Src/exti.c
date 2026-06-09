#include "exti.h"

/**
  * @brief  初始化 TXMS 引脚的外部中断
  * @note   当前配置为双边沿触发，供协议或时序检测逻辑复用
  * @retval None
  */
void EXTI_Init(void)
{
	/* 配置引脚为双边沿外部中断输入。 */
  GPIO_InitTypeDef  GPIO_InitStruct;
  __HAL_RCC_GPIOA_CLK_ENABLE();                  /* 使能 GPIOA 时钟 */
  GPIO_InitStruct.Mode  = GPIO_MODE_IT_RISING_FALLING;  /* 配置为双边沿中断模式 */
  GPIO_InitStruct.Pull  = GPIO_PULLUP;           /* 开启上拉 */
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;  /* 配置为高速 */
  GPIO_InitStruct.Pin = TXMS_PIN;
  HAL_GPIO_Init(TXMS_GPIO_Port, &GPIO_InitStruct);

  /* 使能 EXTI 中断。 */
  HAL_NVIC_EnableIRQ(EXTI4_15_IRQn);

  /* 配置中断优先级。 */
  HAL_NVIC_SetPriority(EXTI4_15_IRQn, 1, 0);
}
