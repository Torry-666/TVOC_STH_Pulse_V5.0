/*******************************************************************************
 * TVOC 数据处理与浓度算法实现
 ******************************************************************************/
#include "funtion.h"
#include "APP.h"
#include "system_context.h"
#include <math.h>
#include <string.h>

static float TVOC_CalcOriginalResistance(float sensor_adc);
static float TVOC_CalcCalibratedResistance(float original_res);
static float TVOC_CalcCompensatedResistance(float calibrated_res, uint8_t alarm);
static void TVOC_RunAlgorithm(float compensated_res);
static float TVOC_CalcResponse(float baseline_res, float comp_res, uint8_t alarm);
static float TVOC_AlgorithmA(float response);
static float TVOC_AlgorithmB(float response, uint8_t alarm);
static void TVOC_UpdateDerivedGas(void);

/**
  * @brief  用最新 ADC 结果执行一次 TVOC 计算流程
  * @note   处理顺序为：ADC 原始值 -> 标定电阻 -> 温湿度补偿 -> 基线/算法输出
  * @retval None
  */
void ProcessTVOCConcentration(void)
{
	float original_res;
	float calibrated_res;

	/* 统一从 ADC 上下文读取当前 MEMS 传感器采样值。 */
	SystemCtx.adc.Adc = SystemCtx.adc.SensorAD;

	original_res = TVOC_CalcOriginalResistance(SystemCtx.adc.Adc);
	calibrated_res = TVOC_CalcCalibratedResistance(original_res);

	if(SystemCtx.gas.alarm != 0U)
	{
		calibrated_res = 100.0f;
	}

	SystemCtx.adc.MEMS_Res = calibrated_res;
	SystemCtx.adc.comp_MEMS_Res = TVOC_CalcCompensatedResistance(calibrated_res, SystemCtx.gas.alarm);

	/* 预热完成后才允许滑动更新动态基线参考窗口。 */
	if(SystemCtx.baseline.warm_up_done == TRUE)
	{
		Collect_RefWindow();
	}

	TVOC_RunAlgorithm(SystemCtx.adc.comp_MEMS_Res);
}

/* 根据分压关系，把 ADC 码值换算成原始传感器电阻。 */
static float TVOC_CalcOriginalResistance(float sensor_adc)
{
	if(sensor_adc >= (float)VREF)
	{
		sensor_adc = (float)VREF - 1.0f;
	}

	return Ref * (sensor_adc / ((float)VREF - sensor_adc));
}

/* 用出厂标定参数对原始电阻做一次线性校正。 */
static float TVOC_CalcCalibratedResistance(float original_res)
{
	float calibrated_res = SystemCtx.calibra.Cali_Res_A * original_res + SystemCtx.calibra.Cali_Res_B;

	if(calibrated_res <= 0.0f)
	{
		calibrated_res = 0.01f;
	}

	return calibrated_res;
}

/* 叠加温湿度补偿项，得到送入算法的补偿后电阻。 */
static float TVOC_CalcCompensatedResistance(float calibrated_res, uint8_t alarm)
{
	float temp_comp;
	float humi_comp;
	float exponent_sign = 1.0f;

	if(alarm != 0U)
	{
		exponent_sign = -1.0f;
	}

	temp_comp = (SystemCtx.calibra.Cali_Temp_A * SystemCtx.temp_humi.tempcomp * SystemCtx.temp_humi.tempcomp) +
	            (SystemCtx.calibra.Cali_Temp_B * SystemCtx.temp_humi.tempcomp) +
	            SystemCtx.calibra.Cali_Temp_C;
	humi_comp = (SystemCtx.calibra.Cali_Humi_A * SystemCtx.temp_humi.humicomp * SystemCtx.temp_humi.humicomp) +
	            (SystemCtx.calibra.Cali_Humi_B * SystemCtx.temp_humi.humicomp) +
	            SystemCtx.calibra.Cali_Humi_C;

	return calibrated_res * powf(10.0f, (temp_comp + humi_comp) * exponent_sign);
}

/* 运行 TVOC 主算法，并按固件版本选择 A/B 曲线。 */
static void TVOC_RunAlgorithm(float compensated_res)
{
	if(SystemCtx.time.algorithm_ready_flag == FALSE)
	{
		return;
	}

	SystemCtx.gas.response = TVOC_CalcResponse(SystemCtx.baseline.current_baseline,
	                                           compensated_res,
	                                           SystemCtx.gas.alarm);

	if(strcmp(SystemCtx.sys.firmware_version, FIRMWARE_VERSION_A) == 0)
	{
		SystemCtx.gas.TVOC1_1 = TVOC_AlgorithmA(SystemCtx.gas.response);
	}
	else
	{
		SystemCtx.gas.TVOC1_1 = TVOC_AlgorithmB(SystemCtx.gas.response, SystemCtx.gas.alarm);
	}

	TVOC_UpdateDerivedGas();
}

/* 计算响应值，作为 TVOC 曲线的统一输入。 */
static float TVOC_CalcResponse(float baseline_res, float comp_res, uint8_t alarm)
{
	float response;

	if(comp_res <= 0.0f)
	{
		comp_res = 0.01f;
	}

	response = (baseline_res / comp_res) - 1.0f;
	if(alarm != 0U)
	{
		response += 0.5f;
	}

	return response;
}

/* 旧版 A 曲线。 */
static float TVOC_AlgorithmA(float response)
{
	float tvoc;

	if(response < 0.0f)
	{
		tvoc = 0.0f;
	}
	else if(response <= 0.38f)
	{
		tvoc = response * 2.4714f;
	}
	else
	{
		tvoc = 49.66f * response * response - 35.3235f * response + 7.3589f;
	}

	return tvoc * 2.0f;
}

/* 新版 B 曲线，带报警降额。 */
static float TVOC_AlgorithmB(float response, uint8_t alarm)
{
	float tvoc = 0.0f;

	if((response > 0.0f) && (response < 0.2f))
	{
		tvoc = response * 3.0f;
	}
	else if(response < 0.3f)
	{
		tvoc = 6.0f * (response - 0.2f) + 0.6f;
	}
	else if(response >= 0.3f)
	{
		tvoc = 18.0f * (response - 0.3f) + 1.2f;
	}

	if(tvoc < 0.0f)
	{
		tvoc = 0.0f;
	}

	if(alarm != 0U)
	{
		tvoc *= 0.15f;
	}

	return tvoc;
}

/* 把主 TVOC 输出换算成等级、eCO2、eCH2O 等派生量。 */
static void TVOC_UpdateDerivedGas(void)
{
	float tvoc_half;

	if(SystemCtx.gas.TVOC1_1 > 20.0f)
	{
		SystemCtx.gas.TVOC1_1 = 20.0f;
	}
	else if(SystemCtx.gas.TVOC1_1 <= 0.0f)
	{
		SystemCtx.gas.TVOC1_1 = 0.01f;
	}

	tvoc_half = SystemCtx.gas.TVOC1_1 / 2.0f;
	if(tvoc_half <= 0.3f)
	{
		SystemCtx.gas.level = 0x01;
	}
	else if(tvoc_half <= 0.6f)
	{
		SystemCtx.gas.level = 0x02;
	}
	else if(tvoc_half <= 2.0f)
	{
		SystemCtx.gas.level = 0x03;
	}
	else
	{
		SystemCtx.gas.level = 0x04;
	}

	SystemCtx.gas.TVOC2 = (SystemCtx.gas.TVOC1_1 / 20.0f) * 1000.0f;
	SystemCtx.gas.eCO2 = SystemCtx.gas.TVOC2 * 4.6f + 400.0f;
	if(SystemCtx.gas.eCO2 > 4000.0f)
	{
		SystemCtx.gas.eCO2 = 4000.0f;
	}
	else if(SystemCtx.gas.eCO2 < 0.0f)
	{
		SystemCtx.gas.eCO2 = 0.0f;
	}

	SystemCtx.gas.eCH2O = SystemCtx.gas.TVOC1_1 * 0.0189f;
	if(SystemCtx.gas.eCH2O < 0.0f)
	{
		SystemCtx.gas.eCH2O = 0.01f;
	}
	else if(SystemCtx.gas.eCH2O > 0.4f)
	{
		SystemCtx.gas.eCH2O = 0.4f;
	}
}
