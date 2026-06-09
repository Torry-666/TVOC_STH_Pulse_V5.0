/* 时间片调度器接口定义。 */
#ifndef __TASK_H
#define __TASK_H

#ifdef __cplusplus
extern "C" {
#endif

#include "common.h"

typedef void (*AppTaskHandler)(void);

/* 时间片任务编号，顺序就是调度器每轮扫描任务表的顺序。 */
enum
{
	APP_TASK_TIME_BASE = 0,   /* 1 ms 软件时间基准任务 */
	APP_TASK_WATCHDOG,        /* 喂狗任务 */
	APP_TASK_TEMP_HUMI,       /* 温湿度采集任务 */
	APP_TASK_UART_RX,         /* 串口数据解析任务 */
	APP_TASK_POWER_ADC,       /* 功率控制与 ADC 触发任务 */
	APP_TASK_TVOC_CALC,       /* TVOC 浓度计算任务 */
	APP_TASK_SENSOR_ALARM,    /* 传感器故障判断任务 */
	APP_TASK_COUNT            /* 任务总数 */
};

/* 单个时间片任务描述，调度器按周期轮询任务表并执行 handler。 */
typedef struct
{
	uint32_t period_ms;     /* 任务运行周期，单位 ms */
	uint32_t last_run_ms;   /* 任务上一次运行的系统 tick */
	AppTaskHandler handler; /* 任务处理函数 */
	uint8_t enable;         /* TRUE: 任务使能，FALSE: 任务关闭 */
} AppTimeSliceTask;

/* 时间片调度器运行变量。 */
typedef struct
{
	AppTimeSliceTask tasks[APP_TASK_COUNT]; /* 周期任务表 */
	volatile uint32_t systick_ms;           /* SysTick 中断递增的应用层毫秒计数 */
	uint32_t timebase_last_ms;              /* 软件时间基准任务上次处理到的 tick */
	uint32_t second_accumulator_ms;         /* 秒级任务累加器 */
	uint32_t tvoc_startup_elapsed_ms;       /* TVOC 启动/预热阶段统一计时，单位 ms */
	uint32_t algorithm_delay_count_ms;      /* 算法启动延时计数 */
	uint16_t upload_tick_count;             /* 主动上传周期计数，单位 ms */
	uint8_t algorithm_ready_flag;           /* 算法/故障判断启动标志，启动延时结束后置 1 */
} AppTimeSliceContext;

void SystemContext_Init(void);
void Task_Init(void);
void Task_Run(void);
void AppSysTickHook(void);

#ifdef __cplusplus
}
#endif

#endif /* __TASK_H */
