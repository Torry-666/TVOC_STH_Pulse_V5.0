#ifndef __FUNTION_H
#define __FUNTION_H

#ifdef __cplusplus
extern "C" {
#endif

/* TVOC 算法、基线与结果结构定义。 */
#include "common.h"

#define BASELINE_WARM_UP_TIME_MS        (8U * 60U * 1000U) /* 预热时间 8 分钟 */
#define BASELINE_REF_WINDOW_SIZE        40U                /* 动态基线参考窗口大小 40 点 */
#define BASELINE_REF_PERCENTILE_INDEX   2U                 /* 40 点窗口按降序取第 3 个点 */
#define BASELINE_CALI_STABLE_SECONDS    60U                /* 基线校准前等待稳定 60 秒 */
#define BASELINE_CALI_SAMPLE_COUNT      300U               /* 基线校准采样 300 个点 */
#define BASELINE_CALI_TOTAL_SECONDS     (BASELINE_CALI_STABLE_SECONDS + BASELINE_CALI_SAMPLE_COUNT)

/* 旧串口上传协议使用的气体数据帧。 */
typedef struct
{
	uint8_t head;
	uint8_t level;  /* 空气质量等级 */
	uint8_t alarm;  /* 传感器报警标志 */
	uint8_t gas[2];
	uint8_t gas2[2];
	uint8_t gas3[2];
	uint8_t TEMP[2];
	uint8_t HUMI[2];
	uint8_t Crc;
	uint8_t END;
} struct_sendGasData;

/* 温湿度补偿与电阻标定参数。 */
typedef struct
{
	float Cali_Temp_A;      /* 温度补偿二次项系数 A */
	float Cali_Temp_B;      /* 温度补偿一次项系数 B */
	float Cali_Temp_C;      /* 温度补偿常数项 C */
	float factory_baseline; /* 出厂/Flash 保存的基线值 */
	float Cali_Res_A;       /* 电阻标定一次项系数 A */
	float Cali_Res_B;       /* 电阻标定常数项 B */
	float Cali_Humi_A;      /* 湿度补偿二次项系数 A */
	float Cali_Humi_B;      /* 湿度补偿一次项系数 B */
	float Cali_Humi_C;      /* 湿度补偿常数项 C */
} CaliContext;

/* TVOC 算法输入输出结果，便于后续替换不同算法实现。 */
typedef struct
{
	float response; /* 响应值：(current_baseline / calibrated_res) - 1 */
	float TVOC1_1;  /* TVOC 主输出 */
	float TVOC2;    /* TVOC 换算输出 */
	float eCO2;     /* eCO2 输出 */
	float eCH2O;    /* eCH2O 输出 */
	uint8_t alarm;  /* 报警位 */
	uint8_t level;  /* 空气质量等级 */
} GasContext;

/* 上位机通信运行参数。 */
typedef struct
{
	uint32_t send_flag;   /* 允许发送数据 */
	uint8_t auto_flag;    /* 允许自动上传 */
	uint16_t auto_cycle;  /* 主动上传周期，单位 ms */
	char AlgorithmVer;    /* 当前算法版本 */
} AppCommContext;

/* TVOC 基线与预热过程上下文。 */
typedef struct
{
	uint8_t calibration_active;          /* 基线校准标志 */
	uint8_t warm_up_done;                /* 预热完成标志 */
	uint8_t ref_window_ready;            /* 参考窗口已填满标志 */
	uint8_t baseline_initialized;        /* 动态基线已初始化标志 */
	uint8_t save_to_flash_on_complete;   /* 串口校准完成后将基线回写 Flash */
	uint32_t calibration_elapsed_seconds; /* 基线校准计时，单位 s */
	uint32_t warm_up_remaining_ms;        /* 预热剩余时间，单位 ms */
	uint32_t ref_window_index;            /* 参考窗口填充位置 */
	float calibration_res_samples[BASELINE_CALI_SAMPLE_COUNT]; /* 基线校准采样电阻 */
	float calibration_res_sum;            /* 基线校准采样累加和 */
	float calibration_res_average;        /* 基线校准平均电阻 */
	float ref_res_window[BASELINE_REF_WINDOW_SIZE]; /* 动态基线参考窗口 */
	float ref_percentile_res;             /* 参考窗口百分位电阻 */
	float current_baseline;               /* 当前 TVOC 算法基线 */
} BaselineContext;

/* 执行一次 TVOC 浓度计算。 */
void ProcessTVOCConcentration(void);

/* 软件复位入口。 */
void system_Reset(void);

#ifdef __cplusplus
}
#endif

#endif
