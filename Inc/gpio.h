/* GPIO 基础初始化接口。 */
#ifndef __GPIO_H
#define __GPIO_H

#ifdef __cplusplus
extern "C" {
#endif

#include "py32f0xx_hal.h"

/* 初始化板级通用 GPIO。 */
void GPIO_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __GPIO_H */
