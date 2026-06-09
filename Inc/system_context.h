#ifndef __SYSTEM_CONTEXT_H
#define __SYSTEM_CONTEXT_H

#ifdef __cplusplus
extern "C" {
#endif

#include "common.h"
#include "main.h"
#include "adc.h"
#include "AHT25.h"
#include "funtion.h"
#include "power_control.h"
#include "task.h"
#include "Modbus.h"

/*
 * 整机应用层运行数据。
 * HAL 外设句柄由各外设模块单独维护，不放入 SystemCtx。
 */
/*
   typedef struct
  {
	SystemRuntimeContext sys;    //结构体中：固件版本、传感器型号、运行时间

	ADCContext adc;           //结构体中：ADC、传感器数据、传感器校准数据、传感器基线数据、传感器运行参数
	GasContext gas;
	THContext temp_humi;
	CaliContext calibra;
	BaselineContext baseline;
	PowerContext power;
	AppCommContext comm;

	AppTimeSliceContext time;
	ModbusRtuContext modbus;

	} SystemContext;
*/

typedef struct
{
	SystemRuntimeContext sys;    

	ADCContext adc;
	GasContext gas;
	THContext temp_humi;
	CaliContext calibra;
	BaselineContext baseline;
	PowerContext power;
	AppCommContext comm;

	AppTimeSliceContext time;
	ModbusRtuContext modbus;
} SystemContext;

extern SystemContext SystemCtx;

#ifdef __cplusplus
}
#endif

#endif /* __SYSTEM_CONTEXT_H */
