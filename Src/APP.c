/*******************************************************************************
 * 动态基线参考窗口处理
 ******************************************************************************/

#include "APP.h"
#include "funtion.h"
#include "system_context.h"

/* 基线参考窗口相关状态统一保存在 SystemCtx.baseline 中。 */

void Collect_RefWindow(void)
{
	uint8_t i;

	/* 先填满参考窗口，再进入滑动更新。 */
	if(SystemCtx.baseline.ref_window_ready == FALSE)
	{
		SystemCtx.baseline.ref_res_window[SystemCtx.baseline.ref_window_index] = SystemCtx.adc.comp_MEMS_Res;
		SystemCtx.baseline.ref_window_index++;
		if(SystemCtx.baseline.ref_window_index >= BASELINE_REF_WINDOW_SIZE)
		{
			SystemCtx.baseline.ref_window_index = 0U;
			SystemCtx.baseline.ref_window_ready = TRUE;
		}
	}
	else
	{
		/* 滑动窗口整体前移，最后一位写入最新补偿电阻。 */
		for(i = 0U; i < (BASELINE_REF_WINDOW_SIZE - 1U); i++)
		{
			SystemCtx.baseline.ref_res_window[i] = SystemCtx.baseline.ref_res_window[i + 1U];
		}
		SystemCtx.baseline.ref_res_window[BASELINE_REF_WINDOW_SIZE - 1U] = SystemCtx.adc.comp_MEMS_Res;

		/* 排序后取 92% 档位值作为参考值。 */
		CollDataSort(SystemCtx.baseline.ref_res_window, &SystemCtx.baseline.ref_percentile_res);
	}
}


void CollDataSort(float *buffer, float *percentile_res)
{
	uint8_t i;
	uint8_t j;
	float temp;
	float sorted_window[BASELINE_REF_WINDOW_SIZE];

	float *dst = sorted_window;
	float *src = buffer;

	/* 手动复制，保留原逻辑，避免旧版 memcpy 带来采样差异。 */
	for(i = 0U; i < BASELINE_REF_WINDOW_SIZE; i++)
	{
		*dst++ = *src++;
	}

	for(i = 0U; i < (BASELINE_REF_WINDOW_SIZE - 1U); i++)
	{
		for(j = 0U; j < (BASELINE_REF_WINDOW_SIZE - i - 1U); j++)
		{
			/* 左侧值小于右侧值时交换，得到降序结果。 */
			if(sorted_window[j] < sorted_window[j + 1U])
			{
				temp = sorted_window[j];
				sorted_window[j] = sorted_window[j + 1U];
				sorted_window[j + 1U] = temp;
			}
		}
	}

	*percentile_res = sorted_window[BASELINE_REF_PERCENTILE_INDEX];
	if(*percentile_res > SystemCtx.calibra.factory_baseline)
	{
		if(SystemCtx.baseline.baseline_initialized == FALSE)
		{
			SystemCtx.baseline.current_baseline = *percentile_res;
			SystemCtx.baseline.baseline_initialized = TRUE;
		}

		if(*percentile_res > SystemCtx.baseline.current_baseline)
		{
			SystemCtx.baseline.current_baseline = 1.1f * SystemCtx.baseline.current_baseline;
		}
	}
}
