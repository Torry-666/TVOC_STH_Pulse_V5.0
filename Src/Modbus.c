#include "Modbus.h"
#include "flash.h"
#include "usart.h"
#include "system_context.h"
#include <string.h>

/*
 * 简化版 Modbus RTU。
 * 只保留保持寄存器读写，后续业务控制都通过 SystemCtx.modbus.holding_registers[] 映射。
 */
typedef enum
{
	MODBUS_READ_U8 = 0,
	MODBUS_READ_U16,
	MODBUS_READ_U32,
	MODBUS_READ_CHAR,
	MODBUS_READ_FLOAT_SCALED,
	MODBUS_READ_TEMP_SCALED,
	MODBUS_READ_FLOAT_HI,
	MODBUS_READ_FLOAT_LO
} ModbusReadType;

typedef struct
{
	uint16_t address;
	ModbusReadType type;
	const void *source;
	float scale;
} ModbusReadEntry;

static uint8_t Modbus_RTU_CheckFrame(const uint8_t *frame, uint16_t length);
static void Modbus_RTU_HandleFrame(const uint8_t *frame, uint16_t length);
static void Modbus_RTU_ReadHoldingRegisters(const uint8_t *frame, uint16_t length);
static void Modbus_RTU_WriteSingleRegister(const uint8_t *frame, uint16_t length);
static void Modbus_RTU_WriteMultipleRegisters(const uint8_t *frame, uint16_t length);
static uint8_t Modbus_RTU_SendFrame(uint8_t address, const uint8_t *pdu, uint16_t pdu_length);
static uint8_t Modbus_RTU_SendException(uint8_t address, uint8_t function, uint8_t exception_code);
static uint16_t Modbus_RTU_CalcCRC(const uint8_t *data, uint16_t length);
static uint16_t Modbus_ReadU16(const uint8_t *data);
static uint8_t Modbus_ReadMappedRegister(uint16_t address, uint16_t *value);
static uint8_t Modbus_ReadEntryValue(const ModbusReadEntry *entry, uint16_t *value);
static uint8_t Modbus_CheckWriteRange(uint16_t address, uint16_t quantity);
static uint8_t Modbus_IsRuntimeWritableRegister(uint16_t address);
static uint8_t Modbus_IsFlashConfigRegister(uint16_t address);
static uint8_t Modbus_IsWritableRegister(uint16_t address);
static uint8_t Modbus_RangeHasFlashConfigRegister(uint16_t start, uint16_t quantity);
static uint8_t Modbus_WriteRuntimeRegister(uint16_t address, uint16_t value);
static uint8_t Modbus_WriteFlashConfigRegister(uint16_t address, uint16_t value);
static uint8_t Modbus_SetAlgorithmVersion(uint16_t value);
static uint8_t Modbus_SaveFlashRangeIfNeeded(uint16_t start, uint16_t quantity);
static uint8_t Modbus_SaveFlashAndReload(void);
static uint16_t Modbus_ScaledValue(float value, float scale);
static uint16_t Modbus_RawValue(uint32_t value);
static uint32_t Modbus_FloatToBits(float value);
static float Modbus_BitsToFloat(uint32_t bits);
static uint16_t Modbus_FloatWord(float value, uint8_t word_index);
static void Modbus_WriteFloatWord(float *value, uint8_t word_index, uint16_t word);
static uint8_t Modbus_SetSlaveId(uint16_t value);

static const ModbusReadEntry modbus_read_map[] =
{
	{MODBUS_REG_SYS_SLAVE_ID, MODBUS_READ_U8, &SystemCtx.modbus.slave_id, 1.0f},
	{MODBUS_REG_SYS_SEND_FLAG, MODBUS_READ_U32, &SystemCtx.comm.send_flag, 1.0f},
	{MODBUS_REG_SYS_SENSOR_MODEL, MODBUS_READ_U8, &SystemCtx.sys.sensor_model, 1.0f},

	{MODBUS_REG_CLIENT_LEVEL, MODBUS_READ_U8, &SystemCtx.gas.level, 1.0f},
	{MODBUS_REG_CLIENT_ALARM, MODBUS_READ_U8, &SystemCtx.gas.alarm, 1.0f},
	{MODBUS_REG_CLIENT_TVOC, MODBUS_READ_FLOAT_SCALED, &SystemCtx.gas.TVOC1_1, 1000.0f},
	{MODBUS_REG_CLIENT_ECO2, MODBUS_READ_FLOAT_SCALED, &SystemCtx.gas.eCO2, 1.0f},
	{MODBUS_REG_CLIENT_ECH2O, MODBUS_READ_FLOAT_SCALED, &SystemCtx.gas.eCH2O, 1000.0f},
	{MODBUS_REG_CLIENT_TEMP, MODBUS_READ_TEMP_SCALED, &SystemCtx.temp_humi.tempcomp, 100.0f},
	{MODBUS_REG_CLIENT_HUMI, MODBUS_READ_FLOAT_SCALED, &SystemCtx.temp_humi.humicomp, 100.0f},
	{MODBUS_REG_CLIENT_COMRES, MODBUS_READ_FLOAT_SCALED, &SystemCtx.adc.comp_MEMS_Res, 10.0f},
	{MODBUS_REG_CLIENT_RES, MODBUS_READ_FLOAT_SCALED, &SystemCtx.adc.MEMS_Res, 10.0f},
	{MODBUS_REG_CLIENT_POWER, MODBUS_READ_FLOAT_SCALED, &SystemCtx.power.Heater_Power, 100.0f},
	{MODBUS_REG_CLIENT_VH, MODBUS_READ_FLOAT_SCALED, &SystemCtx.power.Heater_Volt, 100.0f},
	{MODBUS_REG_CLIENT_BASELINE, MODBUS_READ_FLOAT_SCALED, &SystemCtx.baseline.current_baseline, 1.0f},
	{MODBUS_REG_CLIENT_HEATER_TIME, MODBUS_READ_U16, &SystemCtx.power.Heater_Time, 1.0f},
	{MODBUS_REG_CLIENT_HEATER_CYCLE, MODBUS_READ_U16, &SystemCtx.power.Heater_Cycle, 1.0f},

	{MODBUS_REG_TEST_MEMS_RES, MODBUS_READ_FLOAT_SCALED, &SystemCtx.adc.MEMS_Res, 10.0f},
	{MODBUS_REG_TEST_TEMP, MODBUS_READ_TEMP_SCALED, &SystemCtx.temp_humi.temp, 100.0f},
	{MODBUS_REG_TEST_HUMI, MODBUS_READ_FLOAT_SCALED, &SystemCtx.temp_humi.humi, 100.0f},
	{MODBUS_REG_TEST_TVOC, MODBUS_READ_FLOAT_SCALED, &SystemCtx.gas.TVOC1_1, 1000.0f},
	{MODBUS_REG_TEST_COMP_MEMS_RES, MODBUS_READ_FLOAT_SCALED, &SystemCtx.adc.comp_MEMS_Res, 1.0f},
	{MODBUS_REG_TEST_POWER_VALUE, MODBUS_READ_FLOAT_SCALED, &SystemCtx.power.Heater_Power, 100.0f},
	{MODBUS_REG_TEST_POWER_VOLT, MODBUS_READ_FLOAT_SCALED, &SystemCtx.power.Heater_Volt, 100.0f},
	{MODBUS_REG_TEST_POWER_TARGET, MODBUS_READ_U16, &SystemCtx.power.Target_Power, 1.0f},
	{MODBUS_REG_TEST_POWER_DUTY, MODBUS_READ_U16, &SystemCtx.power.Duty, 1.0f},
	{MODBUS_REG_TEST_POWER_AUTO_CYCLE, MODBUS_READ_U16, &SystemCtx.comm.auto_cycle, 1.0f},

	{MODBUS_REG_CALI_MEMS_RES_HI, MODBUS_READ_FLOAT_HI, &SystemCtx.adc.MEMS_Res, 1.0f},
	{MODBUS_REG_CALI_MEMS_RES_LO, MODBUS_READ_FLOAT_LO, &SystemCtx.adc.MEMS_Res, 1.0f},
	{MODBUS_REG_CALI_TEMP_HI, MODBUS_READ_FLOAT_HI, &SystemCtx.temp_humi.temp, 1.0f},
	{MODBUS_REG_CALI_TEMP_LO, MODBUS_READ_FLOAT_LO, &SystemCtx.temp_humi.temp, 1.0f},
	{MODBUS_REG_CALI_HUMI_HI, MODBUS_READ_FLOAT_HI, &SystemCtx.temp_humi.humi, 1.0f},
	{MODBUS_REG_CALI_HUMI_LO, MODBUS_READ_FLOAT_LO, &SystemCtx.temp_humi.humi, 1.0f},

	{MODBUS_REG_FLASH_SLAVE_ID, MODBUS_READ_U8, &SystemCtx.modbus.slave_id, 1.0f},
	{MODBUS_REG_FLASH_TARGET_POWER, MODBUS_READ_U16, &SystemCtx.power.Target_Power, 1.0f},
	{MODBUS_REG_FLASH_HEATER_TIME, MODBUS_READ_U16, &SystemCtx.power.Heater_Time, 1.0f},
	{MODBUS_REG_FLASH_HEATER_CYCLE, MODBUS_READ_U16, &SystemCtx.power.Heater_Cycle, 1.0f},
	{MODBUS_REG_FLASH_AUTO_CYCLE, MODBUS_READ_U16, &SystemCtx.comm.auto_cycle, 1.0f},
	{MODBUS_REG_FLASH_RES_A_HI, MODBUS_READ_FLOAT_HI, &SystemCtx.calibra.Cali_Res_A, 1.0f},
	{MODBUS_REG_FLASH_RES_A_LO, MODBUS_READ_FLOAT_LO, &SystemCtx.calibra.Cali_Res_A, 1.0f},
	{MODBUS_REG_FLASH_RES_B_HI, MODBUS_READ_FLOAT_HI, &SystemCtx.calibra.Cali_Res_B, 1.0f},
	{MODBUS_REG_FLASH_RES_B_LO, MODBUS_READ_FLOAT_LO, &SystemCtx.calibra.Cali_Res_B, 1.0f},
	{MODBUS_REG_FLASH_TEMP_A_HI, MODBUS_READ_FLOAT_HI, &SystemCtx.calibra.Cali_Temp_A, 1.0f},
	{MODBUS_REG_FLASH_TEMP_A_LO, MODBUS_READ_FLOAT_LO, &SystemCtx.calibra.Cali_Temp_A, 1.0f},
	{MODBUS_REG_FLASH_TEMP_B_HI, MODBUS_READ_FLOAT_HI, &SystemCtx.calibra.Cali_Temp_B, 1.0f},
	{MODBUS_REG_FLASH_TEMP_B_LO, MODBUS_READ_FLOAT_LO, &SystemCtx.calibra.Cali_Temp_B, 1.0f},
	{MODBUS_REG_FLASH_TEMP_C_HI, MODBUS_READ_FLOAT_HI, &SystemCtx.calibra.Cali_Temp_C, 1.0f},
	{MODBUS_REG_FLASH_TEMP_C_LO, MODBUS_READ_FLOAT_LO, &SystemCtx.calibra.Cali_Temp_C, 1.0f},
	{MODBUS_REG_FLASH_HUMI_A_HI, MODBUS_READ_FLOAT_HI, &SystemCtx.calibra.Cali_Humi_A, 1.0f},
	{MODBUS_REG_FLASH_HUMI_A_LO, MODBUS_READ_FLOAT_LO, &SystemCtx.calibra.Cali_Humi_A, 1.0f},
	{MODBUS_REG_FLASH_HUMI_B_HI, MODBUS_READ_FLOAT_HI, &SystemCtx.calibra.Cali_Humi_B, 1.0f},
	{MODBUS_REG_FLASH_HUMI_B_LO, MODBUS_READ_FLOAT_LO, &SystemCtx.calibra.Cali_Humi_B, 1.0f},
	{MODBUS_REG_FLASH_HUMI_C_HI, MODBUS_READ_FLOAT_HI, &SystemCtx.calibra.Cali_Humi_C, 1.0f},
	{MODBUS_REG_FLASH_HUMI_C_LO, MODBUS_READ_FLOAT_LO, &SystemCtx.calibra.Cali_Humi_C, 1.0f},
	{MODBUS_REG_FLASH_R0_HI, MODBUS_READ_FLOAT_HI, &SystemCtx.calibra.factory_baseline, 1.0f},
	{MODBUS_REG_FLASH_R0_LO, MODBUS_READ_FLOAT_LO, &SystemCtx.calibra.factory_baseline, 1.0f},
	{MODBUS_REG_FLASH_ALGORITHM_VER, MODBUS_READ_CHAR, &SystemCtx.comm.AlgorithmVer, 1.0f}
};

/**
  * @brief  初始化 Modbus RTU 协议层
  * @retval None
  */
void Modbus_RTU_Init(void)
{
	uint8_t slave_id = SystemCtx.modbus.slave_id;

	memset(&SystemCtx.modbus, 0, sizeof(SystemCtx.modbus));
	if(Modbus_SetSlaveId(slave_id) != TRUE)
	{
		SystemCtx.modbus.slave_id = MODBUS_RTU_DEFAULT_SLAVE_ID;
	}
	SystemCtx.modbus.frame_ready = FALSE;
	SystemCtx.modbus.frame_length = 0U;
	SystemCtx.modbus.tx_length = 0U;
	Modbus_RTU_RestartReceive();
}

/**
  * @brief  设置 Modbus 从站地址
  * @param  slave_id 从站地址，有效范围 1-247
  * @retval None
  */
void Modbus_RTU_SetSlaveId(uint8_t slave_id)
{
	(void)Modbus_SetSlaveId(slave_id);
}

/**
  * @brief  获取当前 Modbus 从站地址
  * @retval 当前从站地址
  */
uint8_t Modbus_RTU_GetSlaveId(void)
{
	return SystemCtx.modbus.slave_id;
}

/**
  * @brief  读取本地保持寄存器
  * @param  address 寄存器地址
  * @param  value 输出值
  * @retval TRUE 成功，FALSE 地址无效
  */
uint8_t Modbus_ReadRegister(uint16_t address, uint16_t *value)
{
	if(value == NULL)
	{
		return FALSE;
	}

	if(Modbus_ReadMappedRegister(address, value) == TRUE)
	{
		return TRUE;
	}

	if(address < MODBUS_HOLDING_REGISTER_COUNT)
	{
		*value = SystemCtx.modbus.holding_registers[address];
		return TRUE;
	}

	return FALSE;
}

/**
  * @brief  写入本地保持寄存器
  * @param  address 寄存器地址
  * @param  value 写入值
  * @retval TRUE 成功，FALSE 地址无效
  */
uint8_t Modbus_WriteRegister(uint16_t address, uint16_t value)
{
	if(Modbus_IsFlashConfigRegister(address) == TRUE)
	{
		return Modbus_WriteFlashConfigRegister(address, value);
	}

	if(Modbus_IsRuntimeWritableRegister(address) == TRUE)
	{
		return Modbus_WriteRuntimeRegister(address, value);
	}

	if(address < MODBUS_HOLDING_REGISTER_COUNT)
	{
		SystemCtx.modbus.holding_registers[address] = value;
		return TRUE;
	}

	return FALSE;
}

/**
  * @brief  Modbus 轮询处理函数
  * @retval None
  */
void Modbus_RTU_Poll(void)
{
	if(SystemCtx.modbus.frame_ready == FALSE)
	{
		return;
	}

	if(Modbus_RTU_CheckFrame(SystemCtx.modbus.frame_buffer, SystemCtx.modbus.frame_length) == TRUE)
	{
		Modbus_RTU_HandleFrame(SystemCtx.modbus.frame_buffer, SystemCtx.modbus.frame_length);
	}

	SystemCtx.modbus.frame_ready = FALSE;
}

/**
  * @brief  重新启动 Modbus DMA 接收
  * @retval None
  */
void Modbus_RTU_RestartReceive(void)
{
	memset(SystemCtx.modbus.dma_rx_buffer, 0, sizeof(SystemCtx.modbus.dma_rx_buffer));
	HAL_UART_Receive_DMA(&UartHandle, SystemCtx.modbus.dma_rx_buffer, MODBUS_RTU_RX_BUFFER_SIZE);
}

/**
  * @brief  空闲中断确认一帧后，将 DMA 缓冲区复制到稳定帧缓冲区
  * @param  length 接收到的数据长度
  * @retval None
  */
void Modbus_RTU_OnIdleFrame(uint16_t length)
{
	if((length < MODBUS_RTU_MIN_FRAME_SIZE) || (length > MODBUS_RTU_RX_BUFFER_SIZE))
	{
		SystemCtx.modbus.length_error_count++;
		return;
	}

	if(SystemCtx.modbus.frame_ready == TRUE)
	{
		SystemCtx.modbus.overflow_count++;
		return;
	}

	memcpy(SystemCtx.modbus.frame_buffer, SystemCtx.modbus.dma_rx_buffer, length);
	SystemCtx.modbus.frame_length = length;
	SystemCtx.modbus.frame_ready = TRUE;
}

/**
  * @brief  校验地址和 CRC
  */
static uint8_t Modbus_RTU_CheckFrame(const uint8_t *frame, uint16_t length)
{
	uint16_t calc_crc;
	uint16_t recv_crc;

	if((frame == NULL) || (length < MODBUS_RTU_MIN_FRAME_SIZE))
	{
		SystemCtx.modbus.length_error_count++;
		return FALSE;
	}

	if((frame[0] != SystemCtx.modbus.slave_id) && (frame[0] != MODBUS_RTU_BROADCAST_ID))
	{
		return FALSE;
	}

	calc_crc = Modbus_RTU_CalcCRC(frame, (uint16_t)(length - MODBUS_RTU_CRC_SIZE));
	recv_crc = (uint16_t)frame[length - 2U] | ((uint16_t)frame[length - 1U] << 8);
	if(calc_crc != recv_crc)
	{
		SystemCtx.modbus.crc_error_count++;
		return FALSE;
	}

	return TRUE;
}

/**
  * @brief  功能码分发，只处理保持寄存器读写
  */
static void Modbus_RTU_HandleFrame(const uint8_t *frame, uint16_t length)
{
	switch(frame[1])
	{
		case MODBUS_FUNC_READ_HOLDING_REGS:
			Modbus_RTU_ReadHoldingRegisters(frame, length);
			break;

		case MODBUS_FUNC_WRITE_SINGLE_REG:
			Modbus_RTU_WriteSingleRegister(frame, length);
			break;

		case MODBUS_FUNC_WRITE_MULTI_REGS:
			Modbus_RTU_WriteMultipleRegisters(frame, length);
			break;

		default:
			Modbus_RTU_SendException(frame[0], frame[1], MODBUS_EX_ILLEGAL_FUNCTION);
			break;
	}
}

/**
  * @brief  03：读保持寄存器
  * @note   请求：[addr][03][start_hi][start_lo][qty_hi][qty_lo][crc]
  */
static void Modbus_RTU_ReadHoldingRegisters(const uint8_t *frame, uint16_t length)
{
	uint16_t start;
	uint16_t quantity;
	uint16_t i;
	uint16_t pdu_index;
	uint16_t value;
	uint8_t pdu[MODBUS_RTU_TX_BUFFER_SIZE];

	if(length != 8U)
	{
		Modbus_RTU_SendException(frame[0], frame[1], MODBUS_EX_ILLEGAL_DATA_VALUE);
		return;
	}

	/* 广播不响应读请求。 */
	if(frame[0] == MODBUS_RTU_BROADCAST_ID)
	{
		return;
	}

	start = Modbus_ReadU16(&frame[2]);
	quantity = Modbus_ReadU16(&frame[4]);
	if((quantity == 0U) || (quantity > 125U))
	{
		Modbus_RTU_SendException(frame[0], frame[1], MODBUS_EX_ILLEGAL_DATA_VALUE);
		return;
	}

	pdu[0] = MODBUS_FUNC_READ_HOLDING_REGS;
	pdu[1] = (uint8_t)(quantity * 2U);
	pdu_index = 2U;
	for(i = 0U; i < quantity; i++)
	{
		if(Modbus_ReadRegister((uint16_t)(start + i), &value) == FALSE)
		{
			Modbus_RTU_SendException(frame[0], frame[1], MODBUS_EX_ILLEGAL_DATA_ADDRESS);
			return;
		}
		pdu[pdu_index++] = (uint8_t)(value >> 8);
		pdu[pdu_index++] = (uint8_t)(value & 0x00FFU);
	}

	Modbus_RTU_SendFrame(frame[0], pdu, pdu_index);
}

/**
  * @brief  06：写单个保持寄存器
  * @note   请求和响应相同：[addr][06][reg_hi][reg_lo][value_hi][value_lo][crc]
  */
static void Modbus_RTU_WriteSingleRegister(const uint8_t *frame, uint16_t length)
{
	uint16_t address;
	uint16_t value;

	if(length != 8U)
	{
		Modbus_RTU_SendException(frame[0], frame[1], MODBUS_EX_ILLEGAL_DATA_VALUE);
		return;
	}

	address = Modbus_ReadU16(&frame[2]);
	value = Modbus_ReadU16(&frame[4]);
	if(Modbus_WriteRegister(address, value) == FALSE)
	{
		Modbus_RTU_SendException(frame[0], frame[1], MODBUS_EX_ILLEGAL_DATA_ADDRESS);
		return;
	}

	if(Modbus_SaveFlashRangeIfNeeded(address, 1U) != TRUE)
	{
		Modbus_RTU_SendException(frame[0], frame[1], MODBUS_EX_SLAVE_DEVICE_FAILURE);
		return;
	}

	if(frame[0] != MODBUS_RTU_BROADCAST_ID)
	{
		/* 正常响应回显功能码、地址和值，PDU 长度固定为 5 字节。 */
		Modbus_RTU_SendFrame(frame[0], &frame[1], 5U);
	}
}

/**
  * @brief  10：写多个保持寄存器
  * @note   请求：[addr][10][start][qty][byte_count][data...][crc]
  */
static void Modbus_RTU_WriteMultipleRegisters(const uint8_t *frame, uint16_t length)
{
	uint16_t start;
	uint16_t quantity;
	uint16_t i;
	uint16_t expected_length;
	uint8_t byte_count;
	uint8_t pdu[5];

	if(length < 11U)
	{
		Modbus_RTU_SendException(frame[0], frame[1], MODBUS_EX_ILLEGAL_DATA_VALUE);
		return;
	}

	start = Modbus_ReadU16(&frame[2]);
	quantity = Modbus_ReadU16(&frame[4]);
	byte_count = frame[6];
	expected_length = (uint16_t)(9U + byte_count);

	if((quantity == 0U) || (quantity > 123U) || (byte_count != (quantity * 2U)) || (length != expected_length))
	{
		Modbus_RTU_SendException(frame[0], frame[1], MODBUS_EX_ILLEGAL_DATA_VALUE);
		return;
	}

	if(Modbus_CheckWriteRange(start, quantity) == FALSE)
	{
		Modbus_RTU_SendException(frame[0], frame[1], MODBUS_EX_ILLEGAL_DATA_ADDRESS);
		return;
	}

	for(i = 0U; i < quantity; i++)
	{
		if(Modbus_WriteRegister((uint16_t)(start + i), Modbus_ReadU16(&frame[7U + (i * 2U)])) == FALSE)
		{
			Modbus_RTU_SendException(frame[0], frame[1], MODBUS_EX_ILLEGAL_DATA_ADDRESS);
			return;
		}
	}

	if(Modbus_SaveFlashRangeIfNeeded(start, quantity) != TRUE)
	{
		Modbus_RTU_SendException(frame[0], frame[1], MODBUS_EX_SLAVE_DEVICE_FAILURE);
		return;
	}

	if(frame[0] != MODBUS_RTU_BROADCAST_ID)
	{
		/* 响应：[10][start_hi][start_lo][qty_hi][qty_lo] */
		pdu[0] = MODBUS_FUNC_WRITE_MULTI_REGS;
		pdu[1] = frame[2];
		pdu[2] = frame[3];
		pdu[3] = frame[4];
		pdu[4] = frame[5];
		Modbus_RTU_SendFrame(frame[0], pdu, sizeof(pdu));
	}
}

/**
  * @brief  组装并发送完整 Modbus RTU 响应帧
  */
static uint8_t Modbus_RTU_SendFrame(uint8_t address, const uint8_t *pdu, uint16_t pdu_length)
{
	uint16_t crc;
	uint16_t frame_length;

	if((pdu == NULL) || ((pdu_length + 1U + MODBUS_RTU_CRC_SIZE) > MODBUS_RTU_TX_BUFFER_SIZE))
	{
		return FALSE;
	}

	frame_length = 0U;
	SystemCtx.modbus.tx_buffer[frame_length++] = address;
	memcpy(&SystemCtx.modbus.tx_buffer[frame_length], pdu, pdu_length);
	frame_length += pdu_length;

	crc = Modbus_RTU_CalcCRC(SystemCtx.modbus.tx_buffer, frame_length);
	SystemCtx.modbus.tx_buffer[frame_length++] = (uint8_t)(crc & 0x00FFU);
	SystemCtx.modbus.tx_buffer[frame_length++] = (uint8_t)((crc >> 8) & 0x00FFU);
	SystemCtx.modbus.tx_length = frame_length;

	return USART_QueueTransmit(SystemCtx.modbus.tx_buffer, SystemCtx.modbus.tx_length);
}

/**
  * @brief  发送 Modbus 异常响应
  */
static uint8_t Modbus_RTU_SendException(uint8_t address, uint8_t function, uint8_t exception_code)
{
	uint8_t pdu[2];

	if(address == MODBUS_RTU_BROADCAST_ID)
	{
		return TRUE;
	}

	pdu[0] = function | 0x80U;
	pdu[1] = exception_code;

	return Modbus_RTU_SendFrame(address, pdu, sizeof(pdu));
}

/**
  * @brief  计算 Modbus RTU CRC16
  */
static uint16_t Modbus_RTU_CalcCRC(const uint8_t *data, uint16_t length)
{
	uint16_t crc = 0xFFFFU;
	uint16_t pos;
	uint8_t bit;

	for(pos = 0U; pos < length; pos++)
	{
		crc ^= data[pos];
		for(bit = 0U; bit < 8U; bit++)
		{
			if((crc & 0x0001U) != 0U)
			{
				crc >>= 1;
				crc ^= 0xA001U;
			}
			else
			{
				crc >>= 1;
			}
		}
	}

	return crc;
}

static uint16_t Modbus_ReadU16(const uint8_t *data)
{
	return ((uint16_t)data[0] << 8) | data[1];
}

static uint8_t Modbus_ReadMappedRegister(uint16_t address, uint16_t *value)
{
	uint16_t i;

	for(i = 0U; i < (uint16_t)(sizeof(modbus_read_map) / sizeof(modbus_read_map[0])); i++)
	{
		if(modbus_read_map[i].address == address)
		{
			return Modbus_ReadEntryValue(&modbus_read_map[i], value);
		}
	}

	return FALSE;
}

static uint8_t Modbus_ReadEntryValue(const ModbusReadEntry *entry, uint16_t *value)
{
	float f32_value;

	if((entry == NULL) || (value == NULL))
	{
		return FALSE;
	}

	switch(entry->type)
	{
		case MODBUS_READ_U8:
			*value = (uint16_t)(*(const uint8_t *)entry->source);
			return TRUE;

		case MODBUS_READ_U16:
			*value = *(const uint16_t *)entry->source;
			return TRUE;

		case MODBUS_READ_U32:
			*value = Modbus_RawValue(*(const uint32_t *)entry->source);
			return TRUE;

		case MODBUS_READ_CHAR:
			*value = (uint16_t)(*(const char *)entry->source);
			return TRUE;

		case MODBUS_READ_FLOAT_SCALED:
			*value = Modbus_ScaledValue(*(const float *)entry->source, entry->scale);
			return TRUE;

		case MODBUS_READ_TEMP_SCALED:
			f32_value = *(const float *)entry->source;
			*value = Modbus_ScaledValue(f32_value + 40.0f, entry->scale);
			return TRUE;

		case MODBUS_READ_FLOAT_HI:
			*value = Modbus_FloatWord(*(const float *)entry->source, 0U);
			return TRUE;

		case MODBUS_READ_FLOAT_LO:
			*value = Modbus_FloatWord(*(const float *)entry->source, 1U);
			return TRUE;

		default:
			break;
	}

	return FALSE;
}

static uint8_t Modbus_CheckWriteRange(uint16_t address, uint16_t quantity)
{
	uint16_t i;

	if(quantity == 0U)
	{
		return FALSE;
	}

	for(i = 0U; i < quantity; i++)
	{
		if(Modbus_IsWritableRegister((uint16_t)(address + i)) == FALSE)
		{
			return FALSE;
		}
	}

	return TRUE;
}

static uint8_t Modbus_IsRuntimeWritableRegister(uint16_t address)
{
	switch(address)
	{
		case MODBUS_REG_SYS_SLAVE_ID:
		case MODBUS_REG_SYS_SEND_FLAG:
		case MODBUS_REG_TEST_POWER_TARGET:
		case MODBUS_REG_TEST_POWER_DUTY:
		case MODBUS_REG_TEST_POWER_AUTO_CYCLE:
			return TRUE;
		default:
			return FALSE;
	}
}

static uint8_t Modbus_IsFlashConfigRegister(uint16_t address)
{
	return ((address >= MODBUS_REG_FLASH_BASE) &&
	        (address <= MODBUS_REG_FLASH_R0_LO)) ? TRUE : FALSE;
}

static uint8_t Modbus_IsWritableRegister(uint16_t address)
{
	return ((Modbus_IsFlashConfigRegister(address) == TRUE) ||
	        (Modbus_IsRuntimeWritableRegister(address) == TRUE) ||
	        (address < MODBUS_HOLDING_REGISTER_COUNT)) ? TRUE : FALSE;
}

static uint8_t Modbus_RangeHasFlashConfigRegister(uint16_t start, uint16_t quantity)
{
	uint16_t i;

	for(i = 0U; i < quantity; i++)
	{
		if(Modbus_IsFlashConfigRegister((uint16_t)(start + i)) == TRUE)
		{
			return TRUE;
		}
	}

	return FALSE;
}

static uint8_t Modbus_WriteRuntimeRegister(uint16_t address, uint16_t value)
{
	switch(address)
	{
		case MODBUS_REG_SYS_SLAVE_ID:
			return Modbus_SetSlaveId(value);
		case MODBUS_REG_SYS_SEND_FLAG:
			SystemCtx.comm.send_flag = (value != 0U) ? 1U : 0U;
			return TRUE;
		case MODBUS_REG_TEST_POWER_TARGET:
			SystemCtx.power.Target_Power = value;
			return TRUE;
		case MODBUS_REG_TEST_POWER_DUTY:
			SystemCtx.power.Duty = value;
			return TRUE;
		case MODBUS_REG_TEST_POWER_AUTO_CYCLE:
			SystemCtx.comm.auto_cycle = value;
			return TRUE;
		default:
			return FALSE;
	}
}

static uint8_t Modbus_WriteFlashConfigRegister(uint16_t address, uint16_t value)
{
	switch(address)
	{
		case MODBUS_REG_FLASH_SLAVE_ID:
			return Modbus_SetSlaveId(value);
		case MODBUS_REG_FLASH_TARGET_POWER:
			SystemCtx.power.Target_Power = value;
			return TRUE;
		case MODBUS_REG_FLASH_HEATER_TIME:
			SystemCtx.power.Heater_Time = value;
			return TRUE;
		case MODBUS_REG_FLASH_HEATER_CYCLE:
			SystemCtx.power.Heater_Cycle = value;
			return TRUE;
		case MODBUS_REG_FLASH_AUTO_CYCLE:
			SystemCtx.comm.auto_cycle = value;
			return TRUE;
		case MODBUS_REG_FLASH_ALGORITHM_VER:
			return Modbus_SetAlgorithmVersion(value);
		case MODBUS_REG_FLASH_RES_A_HI:
			Modbus_WriteFloatWord(&SystemCtx.calibra.Cali_Res_A, 0U, value);
			return TRUE;
		case MODBUS_REG_FLASH_RES_A_LO:
			Modbus_WriteFloatWord(&SystemCtx.calibra.Cali_Res_A, 1U, value);
			return TRUE;
		case MODBUS_REG_FLASH_RES_B_HI:
			Modbus_WriteFloatWord(&SystemCtx.calibra.Cali_Res_B, 0U, value);
			return TRUE;
		case MODBUS_REG_FLASH_RES_B_LO:
			Modbus_WriteFloatWord(&SystemCtx.calibra.Cali_Res_B, 1U, value);
			return TRUE;
		case MODBUS_REG_FLASH_TEMP_A_HI:
			Modbus_WriteFloatWord(&SystemCtx.calibra.Cali_Temp_A, 0U, value);
			return TRUE;
		case MODBUS_REG_FLASH_TEMP_A_LO:
			Modbus_WriteFloatWord(&SystemCtx.calibra.Cali_Temp_A, 1U, value);
			return TRUE;
		case MODBUS_REG_FLASH_TEMP_B_HI:
			Modbus_WriteFloatWord(&SystemCtx.calibra.Cali_Temp_B, 0U, value);
			return TRUE;
		case MODBUS_REG_FLASH_TEMP_B_LO:
			Modbus_WriteFloatWord(&SystemCtx.calibra.Cali_Temp_B, 1U, value);
			return TRUE;
		case MODBUS_REG_FLASH_TEMP_C_HI:
			Modbus_WriteFloatWord(&SystemCtx.calibra.Cali_Temp_C, 0U, value);
			return TRUE;
		case MODBUS_REG_FLASH_TEMP_C_LO:
			Modbus_WriteFloatWord(&SystemCtx.calibra.Cali_Temp_C, 1U, value);
			return TRUE;
		case MODBUS_REG_FLASH_HUMI_A_HI:
			Modbus_WriteFloatWord(&SystemCtx.calibra.Cali_Humi_A, 0U, value);
			return TRUE;
		case MODBUS_REG_FLASH_HUMI_A_LO:
			Modbus_WriteFloatWord(&SystemCtx.calibra.Cali_Humi_A, 1U, value);
			return TRUE;
		case MODBUS_REG_FLASH_HUMI_B_HI:
			Modbus_WriteFloatWord(&SystemCtx.calibra.Cali_Humi_B, 0U, value);
			return TRUE;
		case MODBUS_REG_FLASH_HUMI_B_LO:
			Modbus_WriteFloatWord(&SystemCtx.calibra.Cali_Humi_B, 1U, value);
			return TRUE;
		case MODBUS_REG_FLASH_HUMI_C_HI:
			Modbus_WriteFloatWord(&SystemCtx.calibra.Cali_Humi_C, 0U, value);
			return TRUE;
		case MODBUS_REG_FLASH_HUMI_C_LO:
			Modbus_WriteFloatWord(&SystemCtx.calibra.Cali_Humi_C, 1U, value);
			return TRUE;
		case MODBUS_REG_FLASH_R0_HI:
			Modbus_WriteFloatWord(&SystemCtx.calibra.factory_baseline, 0U, value);
			SystemCtx.baseline.current_baseline = SystemCtx.calibra.factory_baseline;
			return TRUE;
		case MODBUS_REG_FLASH_R0_LO:
			Modbus_WriteFloatWord(&SystemCtx.calibra.factory_baseline, 1U, value);
			SystemCtx.baseline.current_baseline = SystemCtx.calibra.factory_baseline;
			return TRUE;
		default:
			return FALSE;
	}
}

static uint8_t Modbus_SetAlgorithmVersion(uint16_t value)
{
	switch(value)
	{
		case (uint16_t)'A':
			SystemCtx.comm.AlgorithmVer = 'A';
			strcpy(SystemCtx.sys.firmware_version, FIRMWARE_VERSION_A);
			return TRUE;

		case (uint16_t)'B':
			SystemCtx.comm.AlgorithmVer = 'B';
			strcpy(SystemCtx.sys.firmware_version, FIRMWARE_VERSION_B);
			return TRUE;

		default:
			return FALSE;
	}
}

static uint8_t Modbus_SaveFlashRangeIfNeeded(uint16_t start, uint16_t quantity)
{
	if(Modbus_RangeHasFlashConfigRegister(start, quantity) == FALSE)
	{
		return TRUE;
	}

	return Modbus_SaveFlashAndReload();
}

static uint8_t Modbus_SaveFlashAndReload(void)
{
	if(Flash_Download(DataStarAddres, FLASH_End_Addres) != TRUE)
	{
		return FALSE;
	}

	GetFlash(DataStarAddres);
	return TRUE;
}

static uint16_t Modbus_ScaledValue(float value, float scale)
{
	int32_t scaled_value;
	float scaled_float = value * scale;

	/* 客户寄存器只发无符号 16 位数据，异常负值直接钳位到 0。 */
	if(scaled_float <= 0.0f)
	{
		return 0U;
	}

	scaled_value = (int32_t)(scaled_float + 0.5f);
	if(scaled_value > 65535L)
	{
		return 0xFFFFU;
	}

	return (uint16_t)scaled_value;
}

/* 温度可能为负数，按协议先整体上移 40，再放大 100 倍发送。 */
static uint16_t Modbus_RawValue(uint32_t value)
{
	if(value > 0xFFFFUL)
	{
		return 0xFFFFU;
	}

	return (uint16_t)value;
}

static uint32_t Modbus_FloatToBits(float value)
{
	uint32_t bits;

	memcpy(&bits, &value, sizeof(bits));
	return bits;
}

static float Modbus_BitsToFloat(uint32_t bits)
{
	float value;

	memcpy(&value, &bits, sizeof(value));
	return value;
}

static uint16_t Modbus_FloatWord(float value, uint8_t word_index)
{
	uint32_t bits = Modbus_FloatToBits(value);

	/* Modbus 浮点拆分顺序固定，IEEE754 高字在前、低字在后。 */
	if(word_index == 0U)
	{
		return (uint16_t)(bits >> 16);
	}

	return (uint16_t)(bits & 0xFFFFU);
}

static void Modbus_WriteFloatWord(float *value, uint8_t word_index, uint16_t word)
{
	uint32_t bits;

	if(value == NULL)
	{
		return;
	}

	bits = Modbus_FloatToBits(*value);
	if(word_index == 0U)
	{
		bits = (bits & 0x0000FFFFU) | ((uint32_t)word << 16);
	}
	else
	{
		bits = (bits & 0xFFFF0000U) | word;
	}

	*value = Modbus_BitsToFloat(bits);
}

static uint8_t Modbus_SetSlaveId(uint16_t value)
{
	if((value > MODBUS_RTU_BROADCAST_ID) && (value <= MODBUS_RTU_MAX_SLAVE_ID))
	{
		SystemCtx.modbus.slave_id = (uint8_t)value;
		return TRUE;
	}

	return FALSE;
}
