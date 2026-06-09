/* 主程序入口与全局固件版本定义。 */
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "py32f0xx_hal.h"
#include "common.h"

/* 固件版本字符串定义。 */
#define FIRMWARE_VERSION_SIZE     55U
#define FIRMWARE_VERSION_DEFAULT  "TVOC_STH_Pulse_V4.4"
#define FIRMWARE_VERSION_A        "TVOC_STH_Pulse_V4.4_A"
#define FIRMWARE_VERSION_B        "TVOC_STH_Pulse_V4.4_B"

/* 传感器型号枚举，供上位机识别产品类型。 */
typedef enum
{
	SENSOR_MODEL_NONE = 0U,            /* 无设备 */
	SENSOR_MODEL_SOCKET = 1U,          /* Socket */
	SENSOR_MODEL_TVOC_TEMP_HUMI = 2U,  /* TVOC 温湿度 */
	SENSOR_MODEL_METHANE = 3U          /* 甲烷传感器 */
} SensorModel;

/*
 * 默认传感器型号。
 * 该值仅在上电初始化时写入 RAM，不保存到 Flash，
 * 后续通过修改程序并重新烧录来区分不同产品型号。
 */
#define SENSOR_MODEL_DEFAULT      SENSOR_MODEL_TVOC_TEMP_HUMI

/* 系统运行时基础信息。 */
typedef struct
{
	uint32_t uptime_seconds;                        /* 自启动以来的运行秒数 */   //运行时间
	uint8_t sensor_model;                           /* 8 位传感器型号，见 SensorModel */   //传感器型号
	char firmware_version[FIRMWARE_VERSION_SIZE];  /* 当前固件版本字符串 */    //当前固件版本
} SystemRuntimeContext;

/* 全局错误处理入口。 */
void APP_ErrorHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
