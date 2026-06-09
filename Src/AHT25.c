/*******************************************************************************
 * AHT25 温湿度传感器驱动
 ******************************************************************************/

#include "AHT25.h"
#include "i2c.h"
#include "system_context.h"
#include <string.h>

#define AHT25_I2C I2cHandle

static const uint8_t MeasCmd[] = {0xAC, 0x33, 0x00};

/**
  * @brief  初始化 AHT25，并检查校准状态
  * @retval TRUE 初始化成功，FALSE 初始化失败
  */
uint8_t AHT25_Init(void)
{
	uint8_t Data = 0;

	memset(&SystemCtx.temp_humi, 0, sizeof(SystemCtx.temp_humi));
	SystemCtx.temp_humi.aht25_flag = TRUE;
	SystemCtx.temp_humi.aht25_time_count = AHT25_CollTime;

	/* 上电后读取状态位，bit[3:4] 不为 1 时重新初始化校准寄存器。 */
	if(HAL_I2C_Master_Receive(&AHT25_I2C, AHT25_Addre, &Data, 1, 100) == HAL_OK)
	{
		if((Data & 0x18) != 0x18)
		{
			if(Reset_REG(0x1B) == TRUE)
			{
				if(Reset_REG(0x1C) == TRUE)
				{
					if(Reset_REG(0x1E) == TRUE)
					{
						return TRUE;
					}
				}
			}
			return FALSE;
		}
		return TRUE;
	}

	return FALSE;
}

uint8_t Reset_REG(uint8_t Addr)
{
	uint8_t Buffer[] = {0, 0, 0};

	Buffer[0] = Addr;
	Buffer[1] = 0x00;
	Buffer[2] = 0x00;

	if(HAL_I2C_Master_Transmit(&AHT25_I2C, AHT25_Addre, Buffer, 3, 100) == HAL_OK)
	{
		memset(Buffer, 0, 3);
		if(HAL_I2C_Master_Receive(&AHT25_I2C, AHT25_Addre, Buffer, 3, 100) == HAL_OK)
		{
			Buffer[0] |= 0xB0 | Addr;
			if(HAL_I2C_Master_Transmit(&AHT25_I2C, AHT25_Addre, Buffer, 3, 100) == HAL_OK)
			{
				return TRUE;
			}
		}
	}

	return FALSE;
}

/**
  * @brief  触发一次 AHT25 测量，并等待测量完成
  * @retval TRUE 测量完成，FALSE 测量失败或超时
  */
uint8_t TrigMeas(void)
{
	uint8_t Count;
	uint8_t Stat = 0;

	if(HAL_I2C_Master_Transmit(&AHT25_I2C, AHT25_Addre, (uint8_t *)MeasCmd, 3, 100) == HAL_OK)
	{
		Count = 10;
		while(Count--)
		{
			if(HAL_I2C_Master_Receive(&AHT25_I2C, AHT25_Addre, &Stat, 1, 100) == HAL_OK)
			{
				if((Stat & 0x80) == 0x00)
				{
					return TRUE;
				}
			}
			HAL_Delay(10);
		}
	}

	return FALSE;
}

uint8_t ReaadAHT25Data(uint8_t *Buffer)
{
	if(TrigMeas() == TRUE)
	{
		/* 读取 6 字节测量数据和 1 字节 CRC。 */
		if(HAL_I2C_Master_Receive(&AHT25_I2C, AHT25_Addre, Buffer, 7, 100) == HAL_OK)
		{
			return TRUE;
		}
	}

	return FALSE;
}

/**
  * @brief  获取温湿度，并更新补偿用温湿度
  * @retval TRUE 成功，FALSE 失败，NULL_ 当前未到采样周期
  */
uint8_t GetAirCavityTempHumi(void)
{
	uint8_t Buffer[7] = {0, 0, 0, 0, 0, 0, 0};
	uint32_t TempVal = 0;
	uint32_t HumiVal = 0;

	if(SystemCtx.temp_humi.aht25_flag == TRUE)
	{
		if(ReaadAHT25Data(Buffer) == TRUE)
		{
			if(AHT25DataCheack(Buffer) == TRUE)
			{
				/* 湿度原始值为 20 bit。 */
				HumiVal = (HumiVal | Buffer[1]) << 8;
				HumiVal = (HumiVal | Buffer[2]) << 8;
				HumiVal = HumiVal | Buffer[3];
				HumiVal >>= 4;

				/* 温度原始值为 20 bit。 */
				TempVal = (TempVal | Buffer[3]) << 8;
				TempVal = (TempVal | Buffer[4]) << 8;
				TempVal = TempVal | Buffer[5];
				TempVal &= 0x0FFFFF;

				SystemCtx.temp_humi.humi = HumiVal * 100.0f / 1024.0f / 1024.0f;
				SystemCtx.temp_humi.temp = (TempVal * 200.0f / 1024.0f / 1024.0f) - 50.0f;

				/* 根据当前标定经验值做温湿度补偿偏移。 */
				SystemCtx.temp_humi.humicomp = SystemCtx.temp_humi.humi + 8.0f;
				SystemCtx.temp_humi.tempcomp = SystemCtx.temp_humi.temp - 2.0f;
				if(SystemCtx.temp_humi.humicomp > 100.0f)
				{
					SystemCtx.temp_humi.humicomp = 100.0f;
				}

				SystemCtx.temp_humi.aht25_flag = FALSE;
				SystemCtx.temp_humi.aht25_time_count = AHT25_CollTime;

				return TRUE;
			}
		}
		else
		{
			I2C_Error_Handler();
			SystemCtx.temp_humi.aht25_flag = FALSE;
			SystemCtx.temp_humi.aht25_time_count = AHT25_CollTime;
			return FALSE;
		}
	}

	return NULL_;
}

/*
 * CRC8/MAXIM 校验
 * 多项式：X8 + X5 + X4 + 1，Poly = 0x31
 */
uint8_t Calc_CRC8(uint8_t *message, uint8_t Num)
{
	uint8_t i;
	uint8_t byte;
	uint8_t crc = 0xFF;

	for(byte = 0; byte < Num; byte++)
	{
		crc ^= message[byte];
		for(i = 8; i > 0; --i)
		{
			if(crc & 0x80)
			{
				crc = (crc << 1) ^ 0x31;
			}
			else
			{
				crc = (crc << 1);
			}
		}
	}

	return crc;
}

uint8_t AHT25DataCheack(uint8_t *Data)
{
	uint8_t CrcVal = *(Data + 6);

	if(Calc_CRC8(Data, 6) == CrcVal)
	{
		return TRUE;
	}

	return FALSE;
}

/**
  * @brief  尝试恢复 AHT25 通信
  * @retval TRUE 恢复成功，FALSE 恢复失败
  */
uint8_t AHT25_Recovery(void)
{
	HAL_I2C_DeInit(&AHT25_I2C);
	HAL_Delay(10);
	HAL_I2C_Init(&AHT25_I2C);

	if(AHT25_Init() != TRUE)
	{
		HAL_Delay(100);
		if(AHT25_Init() != TRUE)
		{
			return FALSE;
		}
	}

	return TRUE;
}

/**
  * @brief  I2C 通信错误处理，连续错误后尝试恢复 AHT25
  */
void I2C_Error_Handler(void)
{
	static uint8_t error_count = 0;

	error_count++;
	if(error_count > 3)
	{
		if(AHT25_Recovery() == TRUE)
		{
			error_count = 0;
		}
	}
}
