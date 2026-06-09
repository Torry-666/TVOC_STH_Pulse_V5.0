#ifndef __COMMON_H
#define __COMMON_H

#ifdef __cplusplus
extern "C" {
#endif

/* 工程级公共基础类型定义。 */
#include <stdbool.h>
#include <stdint.h>

/* 统一使用的三态返回值。 */
#define FALSE 0x00U
#define TRUE  0x01U
#define NULL_ 0x02U

#ifdef __cplusplus
}
#endif

#endif /* __COMMON_H */
