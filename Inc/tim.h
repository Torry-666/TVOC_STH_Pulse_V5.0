/* TIM14 PWM 输出接口。 */
#ifndef __TIM_H__
#define __TIM_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "py32f0xx_hal.h"

/* TIM14 自动重装载计数上限。 */
#define COUNTEND 990

extern TIM_HandleTypeDef Tim14Handle;

/* 初始化 TIM14 并启动 PWM 输出。 */
void TIM14_Init(void);
/* 设置指定通道的 PWM 比较值。 */
void PWM_SETPUSLE(TIM_TypeDef *TIMx, uint32_t Channel, uint32_t Duty);

#ifdef __cplusplus
}
#endif

#endif /* __TIM_H__ */
