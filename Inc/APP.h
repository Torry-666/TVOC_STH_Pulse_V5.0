#ifndef _APP_H_
#define _APP_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "common.h"

/* 动态基线参考窗口相关接口。 */
void Collect_RefWindow(void);
void CollDataSort(float *buffer, float *percentile_res);

#ifdef __cplusplus
}
#endif

#endif
