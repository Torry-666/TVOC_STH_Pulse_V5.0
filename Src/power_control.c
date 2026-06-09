#include "power_control.h"
#include "system_context.h"
#include "tim.h"
#include <math.h>
#include <string.h>

/**
  * @brief  初始化功率控制上下文默认值
  * @retval None
  */
void PowerControl_Init(void)
{
	memset(&SystemCtx.power, 0, sizeof(SystemCtx.power));
	SystemCtx.power.Target_Power = Target_powervaul;
	SystemCtx.power.Duty = 200U;
	SystemCtx.power.heating_mode = MODE_CONSTANT_POWER;
  	SystemCtx.power.saved_duty_cycle = SystemCtx.power.Duty;
}

/**
  * @brief  计算加热电压、电流和功率，并根据当前加热模式调节 PWM 占空比
  */
void Constant_Cal(void)
{
	/* 由采样值换算加热器电压、电流和实际功率。 */
	SystemCtx.adc.VH = ((float)SystemCtx.adc.HeaterVolt / 4095.0f) * 6.6f;
	SystemCtx.adc.Heaterfeedback = ((float)SystemCtx.adc.HeaterFeedBack / 4095.0f) * 3.3f;
	SystemCtx.power.Heater_Volt = SystemCtx.adc.VH - SystemCtx.adc.Heaterfeedback + 0.03f;
	SystemCtx.power.Heater_Current = (SystemCtx.adc.Heaterfeedback + 0.01f) / 2.0f;
	SystemCtx.power.Heater_Power = (SystemCtx.power.Heater_Volt * SystemCtx.power.Heater_Current) * 1000.0f;
	SystemCtx.power.FLagDown = false;

	/* 恒功率模式下，按目标功率和实际功率偏差调节 PWM 占空比。 */
	if(SystemCtx.power.heating_mode == MODE_CONSTANT_POWER) {
		if(SystemCtx.adc.Heaterfeedback == 0) {
			SystemCtx.power.Duty = 10;
			PWM_SETPUSLE(TIM14, TIM_CHANNEL_1, SystemCtx.power.Duty);
		}
		else {
			if(SystemCtx.power.Duty >= 799) {
				SystemCtx.power.Duty = 799;
			}
			else {
				if(SystemCtx.power.FLag == false) {
					if((SystemCtx.power.Target_Power - SystemCtx.power.Heater_Power) > Constant_Threshold) {
						SystemCtx.power.Duty += 10;
					}
					else if((SystemCtx.power.Target_Power - SystemCtx.power.Heater_Power) <= Constant_Threshold &&
					        (SystemCtx.power.Target_Power - SystemCtx.power.Heater_Power) > 0) {
						SystemCtx.power.Duty += 1;
					}
					else if(fabs(SystemCtx.power.Target_Power - SystemCtx.power.Heater_Power) >= 0) {
						SystemCtx.power.FLag = true;
					}
				}

				if((SystemCtx.power.Heater_Power - SystemCtx.power.Target_Power) > Constant_ThresholdLow) {
					SystemCtx.power.FLagDown = true;
				}

				if((SystemCtx.power.Heater_Power - SystemCtx.power.Target_Power) > 0 && SystemCtx.power.FLagDown == true) {
					SystemCtx.power.Duty -= 2;
				}
				else if(fabs(SystemCtx.power.Heater_Power - SystemCtx.power.Target_Power) <= 0) {
					SystemCtx.power.FLag = true;
					SystemCtx.power.FLagDown = false;
				}
				else {
					SystemCtx.power.FLag = false;
				}
			}
		}

		PWM_SETPUSLE(TIM14, TIM_CHANNEL_1, SystemCtx.power.Duty);
	}
	else if(SystemCtx.power.heating_mode == MODE_PULSE_HEATING) {
		float power_error = SystemCtx.power.Heater_Power - SystemCtx.power.Target_Power;

		/* 脉冲模式下，只更新高电平阶段使用的保存占空比。 */
		if(fabs(power_error) > 2.0f) {
			if(power_error > 0) {
				SystemCtx.power.saved_duty_cycle -= 1;
			}
			else {
				SystemCtx.power.saved_duty_cycle += 1;
			}

			if(SystemCtx.power.saved_duty_cycle < 10) {
				SystemCtx.power.saved_duty_cycle = 10;
			}

			if(SystemCtx.power.saved_duty_cycle > 799) {
				SystemCtx.power.saved_duty_cycle = 799;
			}
		}
	}
}
