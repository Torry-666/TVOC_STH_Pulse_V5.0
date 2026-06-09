/*******************************************************************************
** 文件名: task.c
** 功能描述: 时间片任务调度和任务实现
*******************************************************************************/

#include "task.h"
#include "system_context.h"
#include "main.h"
#include "AHT25.h"
#include "adc.h"
#include "flash.h"
#include "funtion.h"
#include "iwgd.h"
#include "Modbus.h"
#include "tim.h"
#include "power_control.h"
#include "usart.h"
#include "py32f0xx_it.h"
#include <string.h>

#define APP_TASK_ENABLE              TRUE

/* 时间片周期配置：需要调整任务频率时，优先修改这里。 */
#define APP_TIME_BASE_PERIOD_MS      1U      /* 软件计时任务，1 ms */
#define APP_WATCHDOG_PERIOD_MS       100U    /* 喂狗任务，100 ms */
#define APP_TEMP_HUMI_PERIOD_MS      1000U   /* 温湿度任务：1000ms，内部由 temp_humi.aht25_flag 限制实际读取间隔 */
#define APP_UART_RX_PERIOD_MS        1U      /* 串口解析任务，1 ms，保证接收响应及时。 */
#define APP_POWER_ADC_PERIOD_MS      10U     /* 功率控制与 ADC 触发任务 */
#define APP_TVOC_CALC_PERIOD_MS      1000U   /* TVOC 浓度计算任务 */
#define APP_SENSOR_ALARM_PERIOD_MS   1000U   /* 故障判断任务，1 s */
#define APP_TVOC_PULSE_SWITCH_DELAY_MS  (60U * 1000U)
#define APP_TVOC_ALGORITHM_DELAY_MS     ((uint32_t)(minute))
#define APP_UPTIME_CAP_SECONDS          181U
#define APP_PULSE_HEATING_DEFAULT_TIME_MS   500U
#define APP_PULSE_HEATING_DEFAULT_CYCLE_MS  3000U

static void AppTask_TimeBase(void);
static void AppTask_Watchdog(void);
static void AppTask_TempHumi(void);
static void AppTask_UartRx(void);
static void AppTask_PowerAdc(void);
static void AppTask_TvocCalc(void);
static void AppTask_SensorAlarm(void);
static void AppUpdateAutoUpload(uint32_t elapsed_ms);
static void AppUpdateAht25Delay(uint32_t elapsed_ms);
static void AppUpdateTvocStartup(uint32_t elapsed_ms);
static void AppUpdatePulseHeating(uint32_t elapsed_ms);
static void AppUpdateEverySecond(void);
static void AppUpdateBaselineCalibration(void);
static void AppEnterPulseHeatingMode(void);
static uint8_t AppSaveCurrentBaselineToFlash(void);
static uint32_t AppGetSystemTick(void);

/* 时间片上下文：任务表和调度器内部计数统一放在这里。 */

static const AppTimeSliceTask app_task_table[APP_TASK_COUNT] =
{
	{APP_TIME_BASE_PERIOD_MS,     0U, AppTask_TimeBase,    APP_TASK_ENABLE}, /* 软件计时 */
	{APP_WATCHDOG_PERIOD_MS,      0U, AppTask_Watchdog,    APP_TASK_ENABLE}, /* 喂狗 */
	{APP_TEMP_HUMI_PERIOD_MS,     0U, AppTask_TempHumi,    APP_TASK_ENABLE}, /* 温湿度采集 */
	{APP_UART_RX_PERIOD_MS,       0U, AppTask_UartRx,      APP_TASK_ENABLE}, /* 串口解析 */
	{APP_POWER_ADC_PERIOD_MS,     0U, AppTask_PowerAdc,    APP_TASK_ENABLE}, /* 功率控制 + ADC */
	{APP_TVOC_CALC_PERIOD_MS,     0U, AppTask_TvocCalc,    APP_TASK_ENABLE}, /* TVOC */
	{APP_SENSOR_ALARM_PERIOD_MS,  0U, AppTask_SensorAlarm, APP_TASK_ENABLE}, /* 故障判断 */
};

SystemContext SystemCtx;

void SystemContext_Init(void)
{
	memset(&SystemCtx, 0, sizeof(SystemCtx));
	SystemCtx.sys.sensor_model = (uint8_t)SENSOR_MODEL_DEFAULT;
	strcpy(SystemCtx.sys.firmware_version, FIRMWARE_VERSION_DEFAULT);
	SystemCtx.comm.send_flag = true;
	SystemCtx.comm.auto_flag = true;
	SystemCtx.power.heating_mode = MODE_CONSTANT_POWER;
	SystemCtx.power.saved_duty_cycle = 200U;
	SystemCtx.adc.should_sample_adc = TRUE;
	SystemCtx.temp_humi.aht25_flag = TRUE;
	SystemCtx.temp_humi.aht25_time_count = AHT25_CollTime;
	SystemCtx.baseline.warm_up_remaining_ms = BASELINE_WARM_UP_TIME_MS;
	SystemCtx.comm.AlgorithmVer = 'B';
}

static uint8_t AppSaveCurrentBaselineToFlash(void)
{
	SystemCtx.calibra.factory_baseline = SystemCtx.baseline.current_baseline;
	return Flash_Download(DataStarAddres, FLASH_End_Addres);
}

/**
  * @brief  SysTick 中断每 1 ms 调用一次，用于推进应用层时间基准
  * @param  None
  * @retval None
  */
void AppSysTickHook(void)
{
	SystemCtx.time.systick_ms++;
}

/**
  * @brief  初始化时间片调度器内部计数
  * @param  None
  * @retval None
  */
void Task_Init(void)
{
	uint8_t task_index = 0;
	uint32_t now = 0;

	memset(&SystemCtx.time, 0, sizeof(SystemCtx.time));
	memcpy(SystemCtx.time.tasks, app_task_table, sizeof(SystemCtx.time.tasks));
	now = AppGetSystemTick();
	SystemCtx.time.timebase_last_ms = now;
	SystemCtx.time.second_accumulator_ms = 0U;
	SystemCtx.time.tvoc_startup_elapsed_ms = 0U;
	SystemCtx.time.algorithm_delay_count_ms = 0U;
	SystemCtx.time.upload_tick_count = 0U;
	SystemCtx.time.algorithm_ready_flag = FALSE;

	for(task_index = 0U; task_index < APP_TASK_COUNT; task_index++)
	{
		/* 让所有任务从当前 tick 开始计时，避免启动瞬间集中执行。 */
		SystemCtx.time.tasks[task_index].last_run_ms = now;
	}
}

/**
  * @brief  时间片调度器，主循环中反复调用
  * @param  None
  * @retval None
  */
void Task_Run(void)
{
	uint8_t task_index = 0;
	uint32_t now = AppGetSystemTick();

	for(task_index = 0U; task_index < APP_TASK_COUNT; task_index++)
	{
		/* 使用无符号减法判断超时，可兼容 tick 溢出回绕。 */
		if((SystemCtx.time.tasks[task_index].enable == APP_TASK_ENABLE) &&
		   (SystemCtx.time.tasks[task_index].handler != NULL) &&
		   ((uint32_t)(now - SystemCtx.time.tasks[task_index].last_run_ms) >= SystemCtx.time.tasks[task_index].period_ms))
		{
			SystemCtx.time.tasks[task_index].last_run_ms = now;
			SystemCtx.time.tasks[task_index].handler();
		}
	}
}

/**
  * @brief  获取应用层系统 tick
  * @retval 当前毫秒 tick
  */
static uint32_t AppGetSystemTick(void)
{
	return SystemCtx.time.systick_ms;
}

/**
  * @brief  1 ms 时间基准任务，用于驱动各类软件计时
  * @param  None
  * @retval None
  */
static void AppTask_TimeBase(void)
{
	uint32_t now = AppGetSystemTick();
	uint32_t elapsed_ms = now - SystemCtx.time.timebase_last_ms;

	if(elapsed_ms == 0U)
	{
		return;
	}

	SystemCtx.time.timebase_last_ms = now;

	/* 这些函数原来在 SysTick 中断逻辑中执行，现在放到主循环时间片中处理。 */
	AppUpdateAutoUpload(elapsed_ms);
	AppUpdateAht25Delay(elapsed_ms);
	AppUpdateTvocStartup(elapsed_ms);
	AppUpdatePulseHeating(elapsed_ms);

	SystemCtx.time.second_accumulator_ms += elapsed_ms;
	while(SystemCtx.time.second_accumulator_ms >= 1000U)
	{
		SystemCtx.time.second_accumulator_ms -= 1000U;
		/* 秒级逻辑统一集中在这里处理。 */
		AppUpdateEverySecond();
	}
}

/**
  * @brief  喂狗任务
  * @param  None
  * @retval None
  */
static void AppTask_Watchdog(void)
{
	// IWDG_RestSet();
}

/**
  * @brief  温湿度采集任务
  * @param  None
  * @retval None
  */
static void AppTask_TempHumi(void)
{
	GetAirCavityTempHumi();
}

/**
  * @brief  串口接收完成后的数据解析任务
  * @param  None
  * @retval None
  */
static void AppTask_UartRx(void)
{
	/* 先兼容旧版私有串口协议，再处理 Modbus RTU。 */
	USART_LegacyProtocolPoll();

	/* Modbus RTU 协议轮询处理，接收完成标志由 usart.c 的空闲中断回调置位。 */
	Modbus_RTU_Poll();
}

/**
  * @brief  ADC 软件触发采样任务
  * @note   恒功率模式每 10 ms 触发一组三通道采样；脉冲模式只在高电平窗口内触发
  * @param  None
  * @retval None
  */
/* 先消费上一轮 ADC 结果并更新功率，再根据当前加热模式安排下一次采样。 */
static void AppTask_PowerAdc(void)
{
	if(SystemCtx.adc.data_ready)
	{
		SystemCtx.adc.data_ready = false;
		Constant_Cal();
	}

	if(SystemCtx.power.heating_mode == MODE_CONSTANT_POWER)
	{
		ADC_StartSoftwareSample();
	}
	else if((SystemCtx.power.heating_mode == MODE_PULSE_HEATING) && (SystemCtx.adc.should_sample_adc == TRUE))
	{
		ADC_StartSoftwareSample();
	}
}

/**
  * @brief  ADC 数据处理任务
  * @param  None
  * @retval None
  */
/* TVOC 浓度计算与 10 ms 功率闭环解耦，按 1 s 周期单独执行。 */
static void AppTask_TvocCalc(void)
{
	ProcessTVOCConcentration();
}

/**
  * @brief  传感器故障判断任务
  * @param  None
  * @retval None
  */
static void AppTask_SensorAlarm(void)
{
	if(SystemCtx.time.algorithm_ready_flag)
	{
		/* 加热功率异常或 ADC 满量程时，置报警 bit0。 */
		if((SystemCtx.power.Heater_Power <= 50) || (SystemCtx.adc.Adc >= 4000))
		{
			SystemCtx.gas.alarm |= (1 << 0);
		}

		/* 温湿度数据越界时，置报警 bit1。 */
		if((SystemCtx.temp_humi.humi > 100) || (SystemCtx.temp_humi.humi < 0) ||
		   (SystemCtx.temp_humi.temp > 120) || (SystemCtx.temp_humi.temp < -40))
		{
			SystemCtx.gas.alarm |= (1 << 1);
		}
	}
}

/**
  * @brief  主动上传计时处理
  * @param  elapsed_ms 距离上次处理经过的毫秒数
  * @retval None
  */
static void AppUpdateAutoUpload(uint32_t elapsed_ms)
{
	uint32_t upload_tick;

	if(SystemCtx.comm.auto_cycle == 0U)
	{
		return;
	}

	upload_tick = (uint32_t)SystemCtx.time.upload_tick_count + elapsed_ms;
	if(upload_tick >= SystemCtx.comm.auto_cycle)
	{
		/* 保留余数，避免主循环偶发卡顿时丢失周期精度。 */
		SystemCtx.time.upload_tick_count = (uint16_t)(upload_tick % SystemCtx.comm.auto_cycle);

		if((SystemCtx.comm.send_flag == true) && (SystemCtx.comm.auto_flag == true))
		{
			/* 旧版私有协议自动上传入口先保留，避免默认上电打扰 Modbus 场景。 */
			// Gas_Data(SystemCtx.gas.eCO2, SystemCtx.gas.eCH2O, SystemCtx.gas.TVOC1_1,
			//          SystemCtx.temp_humi.tempcomp, SystemCtx.temp_humi.humicomp);
		}


	}
	else
	{
		SystemCtx.time.upload_tick_count = (uint16_t)upload_tick;
	}
}

/**
  * @brief  AHT25 温湿度传感器采样间隔计时
  * @param  elapsed_ms 距离上次处理经过的毫秒数
  * @retval None
  */
static void AppUpdateAht25Delay(uint32_t elapsed_ms)
{
	/* AHT25 读取完成后拉低 aht25_flag，这里倒计时结束后再允许下一次读取。 */
	if(SystemCtx.temp_humi.aht25_flag == FALSE)
	{
		if(SystemCtx.temp_humi.aht25_time_count > elapsed_ms)
		{
			SystemCtx.temp_humi.aht25_time_count -= elapsed_ms;
		}
		else
		{
			SystemCtx.temp_humi.aht25_time_count = 0U;
			SystemCtx.temp_humi.aht25_flag = TRUE;
		}
	}
}

/**
  * @brief  TVOC 启动/预热阶段统一计时
  * @param  elapsed_ms 距离上次处理经过的毫秒数
  * @retval None
  */
static void AppUpdateTvocStartup(uint32_t elapsed_ms)
{
	uint32_t prev_elapsed_ms = SystemCtx.time.tvoc_startup_elapsed_ms;
	uint32_t next_elapsed_ms = prev_elapsed_ms + elapsed_ms;
	uint32_t uptime_seconds;

	if((next_elapsed_ms < prev_elapsed_ms) || (next_elapsed_ms > BASELINE_WARM_UP_TIME_MS))
	{
		next_elapsed_ms = BASELINE_WARM_UP_TIME_MS;
	}

	SystemCtx.time.tvoc_startup_elapsed_ms = next_elapsed_ms;

	/* 算法放行、脉冲切换和预热完成统一由同一套启动计时驱动。 */
	if(SystemCtx.time.algorithm_ready_flag == FALSE)
	{
		if(next_elapsed_ms >= APP_TVOC_ALGORITHM_DELAY_MS)
		{
			SystemCtx.time.algorithm_delay_count_ms = APP_TVOC_ALGORITHM_DELAY_MS;
			SystemCtx.time.algorithm_ready_flag = TRUE;
		}
		else
		{
			SystemCtx.time.algorithm_delay_count_ms = next_elapsed_ms;
		}
	}
	else
	{
		SystemCtx.time.algorithm_delay_count_ms = APP_TVOC_ALGORITHM_DELAY_MS;
	}

	if(SystemCtx.baseline.warm_up_done == FALSE)
	{
		if(next_elapsed_ms < BASELINE_WARM_UP_TIME_MS)
		{
			SystemCtx.baseline.warm_up_remaining_ms = BASELINE_WARM_UP_TIME_MS - next_elapsed_ms;
		}
		else
		{
			SystemCtx.baseline.warm_up_remaining_ms = 0U;
			SystemCtx.baseline.warm_up_done = TRUE;
		}
	}
	else
	{
		SystemCtx.baseline.warm_up_remaining_ms = 0U;
	}

	uptime_seconds = next_elapsed_ms / 1000U;
	if(uptime_seconds > APP_UPTIME_CAP_SECONDS)
	{
		uptime_seconds = APP_UPTIME_CAP_SECONDS;
	}
	SystemCtx.sys.uptime_seconds = uptime_seconds;

	if((prev_elapsed_ms < APP_TVOC_PULSE_SWITCH_DELAY_MS) &&
	   (next_elapsed_ms >= APP_TVOC_PULSE_SWITCH_DELAY_MS) &&
	   (SystemCtx.power.heating_mode == MODE_CONSTANT_POWER))
	{
		AppEnterPulseHeatingMode();
	}
}

/**
  * @brief  脉冲加热相位控制
  * @param  elapsed_ms 距离上次处理经过的毫秒数
  * @retval None
  */
static void AppUpdatePulseHeating(uint32_t elapsed_ms)
{
	uint32_t pulse_cycle_ms = SystemCtx.power.Heater_Cycle;
	uint32_t heater_time_ms = SystemCtx.power.Heater_Time;
	uint32_t heating_start_ms;

	/* 脉冲模式默认以 3 s 为一个周期，末尾 500 ms 开加热，高电平期间允许 ADC 软件触发采样。 */
	if(SystemCtx.power.heating_mode != MODE_PULSE_HEATING)
	{
		return;
	}

	if(pulse_cycle_ms == 0U)
	{
		pulse_cycle_ms = APP_PULSE_HEATING_DEFAULT_CYCLE_MS;
	}

	if(heater_time_ms == 0U)
	{
		heater_time_ms = APP_PULSE_HEATING_DEFAULT_TIME_MS;
	}

	if(heater_time_ms >= pulse_cycle_ms)
	{
		heater_time_ms = pulse_cycle_ms;
	}

	heating_start_ms = pulse_cycle_ms - heater_time_ms;

	SystemCtx.power.pulse_phase_counter += elapsed_ms;
	while(SystemCtx.power.pulse_phase_counter >= pulse_cycle_ms)
	{
		SystemCtx.power.pulse_phase_counter -= pulse_cycle_ms;
	}

	if(SystemCtx.power.pulse_phase_counter < heating_start_ms)
	{
		/* 非加热阶段：关闭 PWM，不允许 ADC 有效采样。 */
		PWM_SETPUSLE(TIM14, TIM_CHANNEL_1, 0U);
		SystemCtx.adc.should_sample_adc = FALSE;
	}
	else
	{
		/* 高电平加热阶段：恢复保存的占空比，允许 10 ms ADC 采样任务触发采样。 */
		PWM_SETPUSLE(TIM14, TIM_CHANNEL_1, SystemCtx.power.saved_duty_cycle);
		SystemCtx.adc.should_sample_adc = TRUE;
	}
}

/**
  * @brief  秒级任务处理
  * @param  None
  * @retval None
  */
static void AppUpdateEverySecond(void)
{
	/* TVOC 启动阶段时序已统一收口到 AppUpdateTvocStartup()，这里只保留秒级基线校准。 */
	AppUpdateBaselineCalibration();
}

/**
  * @brief  切换到脉冲加热模式
  * @param  None
  * @retval None
  */
static void AppEnterPulseHeatingMode(void)
{
	float target_power = (float)SystemCtx.power.Target_Power;

	SystemCtx.power.heating_mode = MODE_PULSE_HEATING;
	SystemCtx.power.pulse_phase_counter = 0U;
	SystemCtx.adc.should_sample_adc = FALSE;

	/* 若当前功率接近目标功率，保存当前占空比作为脉冲加热占空比。 */
	if((SystemCtx.power.Heater_Power > (target_power - 3.0f)) &&
	   (SystemCtx.power.Heater_Power < (target_power + 3.0f)))
	{
		SystemCtx.power.saved_duty_cycle = SystemCtx.power.Duty;
	}
}

/**
  * @brief  基线校准流程
  * @param  None
  * @retval None
  */
static void AppUpdateBaselineCalibration(void)
{
	uint32_t i;
	uint32_t sample_index;
	static uint8_t calib_ok_msg[] = "Calib OK";
	static uint8_t calib_save_err_msg[] = "Calib Save Err";
	uint8_t *status_msg = calib_ok_msg;
	uint16_t status_msg_len = (uint16_t)strlen((char *)calib_ok_msg);

	/* 先等待 60 s 稳定，之后 300 s 每秒保存一次补偿电阻值。 */
	if((SystemCtx.baseline.calibration_active == TRUE) &&
	   (SystemCtx.baseline.calibration_elapsed_seconds < BASELINE_CALI_TOTAL_SECONDS))
	{
		SystemCtx.baseline.calibration_elapsed_seconds++;

		/* 采样区间为 60-359 s，共 300 个点，避免写越界。 */
		if((SystemCtx.baseline.calibration_elapsed_seconds >= BASELINE_CALI_STABLE_SECONDS) &&
		   (SystemCtx.baseline.calibration_elapsed_seconds < BASELINE_CALI_TOTAL_SECONDS))
		{
			sample_index = SystemCtx.baseline.calibration_elapsed_seconds - BASELINE_CALI_STABLE_SECONDS;
			SystemCtx.baseline.calibration_res_samples[sample_index] = SystemCtx.adc.comp_MEMS_Res;
		}

		if(SystemCtx.baseline.calibration_elapsed_seconds >= BASELINE_CALI_TOTAL_SECONDS)
		{
			/* 计算 300 个采样点的平均值。 */
			SystemCtx.baseline.calibration_res_sum = 0.0f;
			for(i = 0U; i < BASELINE_CALI_SAMPLE_COUNT; i++)
			{
				SystemCtx.baseline.calibration_res_sum += SystemCtx.baseline.calibration_res_samples[i];
			}

			SystemCtx.baseline.calibration_res_average = SystemCtx.baseline.calibration_res_sum / (float)BASELINE_CALI_SAMPLE_COUNT;
			SystemCtx.baseline.current_baseline = SystemCtx.baseline.calibration_res_average * 1.1f;

			if(SystemCtx.baseline.save_to_flash_on_complete == TRUE)
			{
				if(AppSaveCurrentBaselineToFlash() != TRUE)
				{
					status_msg = calib_save_err_msg;
					status_msg_len = (uint16_t)strlen((char *)calib_save_err_msg);
				}
			}

			/* 校准完成后通过串口提示，并清除校准标志。 */
			(void)USART_QueueTransmit(status_msg, status_msg_len);
			SystemCtx.baseline.calibration_active = FALSE;
			SystemCtx.baseline.save_to_flash_on_complete = FALSE;
		}
	}
}
