#include "gpio.h"

/**
  * @brief  初始化板级通用 GPIO
  * @note   当前仅使用 PB6 作为普通推挽输出，其余历史引脚配置保留为注释参考
  * @retval None
  */
void GPIO_Init(void)
{
  GPIO_InitTypeDef  GPIO_InitStruct;

	/* 使能 GPIOB 时钟。 */
  __HAL_RCC_GPIOB_CLK_ENABLE();                          /* GPIOB 时钟使能 */

	/* 历史输入配置保留，当前版本未启用。 */
//	GPIO_InitStruct.Pin = TXMS_PIN|GPIO_PIN_2|GPIO_PIN_3;
//  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;            /* 设置为输入模式 */
//  GPIO_InitStruct.Pull = GPIO_PULLUP;                /* 开启上拉 */
//  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;      /* GPIO 速度 */
//  HAL_GPIO_Init(TXMS_GPIO_Port, &GPIO_InitStruct);   /* GPIO 初始化 */

	GPIO_InitStruct.Pin = GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;          /* 设置为推挽输出模式 */
  GPIO_InitStruct.Pull = GPIO_NOPULL;                  /* 不使用上下拉 */
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;        /* GPIO 速度 */
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);              /* GPIO 初始化 */

	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET); /* 默认输出高电平 */
}
