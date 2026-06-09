#ifndef __POWER_CONTROL_H
#define __POWER_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

/* 加热功率控制与 PWM 占空比调节接口。 */
#include "common.h"
#include "adc.h"

/* 功率控制参数。 */
#define Constant_Threshold     10
#define Constant_ThresholdLow  2
#define PWM_Duty
#define Target_powervaul       130

/* 加热控制运行时状态。 */
typedef struct
{
	float Heater_Current;         /* 当前加热电流 */
	float Heater_Power;           /* 当前加热功率，单位 mW */
	float Heater_Volt;            /* 当前加热电压 */
	uint8_t FLag;                 /* 恒功率收敛状态标志 */
	uint8_t FLagDown;             /* 功率过冲回调标志 */
	uint16_t Target_Power;        /* 目标功率 */
	uint16_t Duty;                /* 当前 PWM 占空比 */
	uint16_t Heater_Time;         /* 加热时间，单位 ms */
	uint16_t Heater_Cycle;        /* 加热周期，单位 ms */
	HeatingMode heating_mode;     /* 当前加热模式 */
	uint16_t saved_duty_cycle;    /* 脉冲加热阶段使用的占空比 */
	uint32_t pulse_phase_counter; /* 脉冲加热相位计数，单位 ms */
} PowerContext;

/* 初始化功率控制上下文。 */
void PowerControl_Init(void);
/* 根据最新采样值更新功率与占空比。 */
void Constant_Cal(void);

#ifdef __cplusplus
}
#endif

#endif /* __POWER_CONTROL_H */
