#ifndef _IWDG_H_
#define _IWDG_H_

#ifdef __cplusplus
extern "C" {
#endif

/* 独立看门狗模块接口。 */
#include "common.h"
#include "py32f0xx_hal.h"

extern IWDG_HandleTypeDef IwdgHandle;

/* 初始化独立看门狗。 */
void IWDG_Init(void);
/* 刷新独立看门狗计数器。 */
void IWDG_RestSet(void);

#ifdef __cplusplus
}
#endif

#endif /* _IWDG_H_ */
