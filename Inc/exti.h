#ifndef _EXTI_H_
#define _EXTI_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "py32f0xx_hal.h"

#define TXMS_PIN GPIO_PIN_4
#define TXMS_GPIO_Port GPIOA

/* 初始化 TXMS 引脚外部中断。 */
void EXTI_Init(void);

#ifdef __cplusplus
}
#endif

#endif
