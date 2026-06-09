#include "flash.h"
#include "main.h"
#include "Modbus.h"
#include "system_context.h"
#include "py32f0xx_hal.h"
#include <string.h>

#define FLASH_AREA_COUNT 2U
#define FLASH_AREA_A_INDEX 0U
#define FLASH_AREA_B_INDEX 1U

/*
 * Flash 参数存储模块。
 * 设计目标：
 * 1. 使用 A/B 双区冗余保存参数，降低掉电或写入失败导致的参数丢失风险。
 * 2. 每帧参数带帧头、帧尾、SaveCount 和 Crc，启动时可判断数据是否有效。
 * 3. struct_FLASH_Data 同时提供字段视图和字节视图，便于业务访问与整帧读写。
 * 4. 只有参数变化或区域损坏时才擦写 Flash，减少无意义写入次数。
 * 5. 启动时若发现只有一个区有效，会自动用有效数据修复另一区。
 */

/* 单个 Flash 参数区的地址范围。 */
/* 旧的全局擦除配置变量已停用，改为函数内局部变量。 */
// FLASH_EraseInitTypeDef EraseInitStruct;

/* A/B 双区保存同一份参数记录。 */
static const FlashArea flash_areas[FLASH_AREA_COUNT] =
{
	{FLASH_AREA_A_START_ADDR, FLASH_AREA_A_END_ADDR},
	{FLASH_AREA_B_START_ADDR, FLASH_AREA_B_END_ADDR}
};

/* 本文件内部辅助函数。 */
static uint8_t Flash_WriteArea(const FlashArea *area, const struct_FLASH_Data *record);
static uint8_t Flash_ReadArea(const FlashArea *area, struct_FLASH_Data *record);
static uint8_t Flash_GetActiveIndex(const uint8_t valid[], const struct_FLASH_Data records[]);
static uint8_t Flash_GetBackupIndex(uint8_t active_index);
static uint32_t Flash_GetNextSaveCount(uint32_t save_count);
static uint8_t Flash_RecordIsValid(const struct_FLASH_Data *record);
static uint8_t Flash_RecordIsSame(const struct_FLASH_Data *left, const struct_FLASH_Data *right);
static uint8_t Flash_RecordChecksum(const struct_FLASH_Data *record);
static uint8_t Flash_Checksum(const uint8_t *data, uint32_t size);
static void Flash_BuildRecord(struct_FLASH_Data *record, uint32_t save_count);
static void Flash_ApplyRecord(const struct_FLASH_Data *record);
static void Flash_LoadDefaultParam(void);

/* 擦除接口封装，供旧接口或其他模块按地址范围擦除参数区。 */
uint8_t ServerData_EraseFlash(uint32_t FLASH_USER_START_ADDR, uint32_t FLASH_USER_END_ADDR)
{
	uint32_t PageError;
	return EraseFlash(FLASH_TYPEERASE_PAGEERASE, FLASH_USER_START_ADDR, FLASH_USER_END_ADDR, &PageError);
}

/* 写入接口封装，上层传入字节流，底层按 32bit 重新组包写入 Flash。 */
uint8_t ServerData_WriteFlash(uint32_t Address, uint8_t *Data, uint32_t Size)
{
	return WriteFlash(FLASH_TYPEPROGRAM_PAGE, Address, Data, Size);
}

/* 读取接口封装，从 Flash 读出字节流到调用方缓存。 */
uint8_t ServerData_ReadFlash(uint32_t Address, uint8_t *Data, uint32_t Size)
{
	ReadFlash(Address, Data, Size);
	return true;
}

/*
 * 擦除指定 Flash 地址范围。
 * FLASH_USER_START_ADDR 与 FLASH_USER_END_ADDR 必须落在同一个参数区范围内。
 * 这里最多重试 3 次，每次失败后延时 10ms，避免偶发擦除失败直接导致保存失败。
 */
uint8_t EraseFlash(uint8_t FLASH_TYPEERASE_, uint32_t FLASH_USER_START_ADDR, uint32_t FLASH_USER_END_ADDR, uint32_t *PageError)
{
	uint8_t Count;
	FLASH_EraseInitTypeDef erase_init;

	erase_init.TypeErase = FLASH_TYPEERASE_;
	erase_init.PageAddress = FLASH_USER_START_ADDR;
	erase_init.NbPages = ((FLASH_USER_END_ADDR - FLASH_USER_START_ADDR) / FLASH_PAGE_SIZE) + 1U;

	Count = 3U;
	while(Count--)
	{
		HAL_FLASH_Unlock();
		if(HAL_FLASHEx_Erase(&erase_init, PageError) == HAL_OK)
		{
			HAL_FLASH_Lock();
			return true;
		}
		HAL_FLASH_Lock();
		HAL_Delay(10);
	}

	return false;
}

/*
 * 按字节流写入 Flash。
 * HAL_FLASH_Program() 当前使用 page/word 编程接口，实际写入单位是 32bit。
 * 因此这里把调用方传入的 Data 每 4 个字节打包成一个 uint32_t。
 * 如果 Size 不是 4 的整数倍，最后一个 word 的高字节会保持为 0。
 */
uint8_t WriteFlash(uint8_t FLASH_TYPEPROGRAM, uint32_t Address, uint8_t *Data, uint32_t Size)
{
	uint8_t Cnt;
	uint32_t Temp;
	uint32_t Buffer;
	uint32_t DataSize = 0U;

	HAL_FLASH_Unlock();

	while((Address < ADDR_FLASH_PAGE_7) && (DataSize < Size))
	{
		Buffer = 0U;
		for(Cnt = 0U; Cnt < 4U; Cnt++)
		{
			Temp = *Data;
			Buffer |= Temp << (Cnt * 8U);
			DataSize++;
			if(DataSize >= Size)
			{
				break;
			}
			Data++;
		}

		if(HAL_FLASH_Program(FLASH_TYPEPROGRAM, Address, &Buffer) == HAL_OK)
		{
			if(DataSize >= Size)
			{
				HAL_FLASH_Lock();
				return true;
			}
			Address += 4U;
		}
		else
		{
			HAL_FLASH_Lock();
			return false;
		}
	}

	HAL_FLASH_Lock();
	return false;
}

/*
 * 按字节流读取 Flash。
 * Flash 实际按 32bit 地址读取，再拆成 4 个字节填入 Data。
 * 这样可以与 WriteFlash() 的字节流接口保持一致。
 */
void ReadFlash(uint32_t Address, uint8_t *Data, uint32_t Size)
{
	uint8_t Count;
	uint32_t Buffer;

	while((Address < ADDR_FLASH_PAGE_7) && (Size > 0U))
	{
		Buffer = *(__IO uint32_t *)(uintptr_t)Address;

		for(Count = 0U; Count < 4U; Count++)
		{
			if(Size == 0U)
			{
				break;
			}
			*Data = (uint8_t)(Buffer >> (Count * 8U));
			Size--;
			Data++;
		}
		Address += 4U;
	}
}

/*
 * 保存当前运行参数。
 * 新写入策略：
 * 1. 先读取 A/B 两个分区，找到当前有效且 SaveCount 最新的活动记录。
 * 2. 用当前运行参数构建一帧记录，并根据头、尾、SaveCount 和 Crc 判断参数是否变化。
 * 3. 参数未变化时，仅在备份区无效或不同步时修复备份区。
 * 4. 参数已变化时，先写备份区，再写活动区，降低掉电破坏旧数据的风险。
 *
 * Address 与 EndAddress 是兼容旧接口保留的参数，当前双区逻辑使用固定宏地址。
 */
uint8_t Flash_Download(uint32_t Address, uint32_t EndAddress)
{
	struct_FLASH_Data records[FLASH_AREA_COUNT];
	struct_FLASH_Data current_record;
	uint8_t valid[FLASH_AREA_COUNT];
	uint8_t active_index;
	uint8_t backup_index;

	(void)Address;
	(void)EndAddress;

	/* 先读出两个分区，后续判断统一基于 valid[] 和 records[]。 */
	valid[FLASH_AREA_A_INDEX] = Flash_ReadArea(&flash_areas[FLASH_AREA_A_INDEX], &records[FLASH_AREA_A_INDEX]);
	valid[FLASH_AREA_B_INDEX] = Flash_ReadArea(&flash_areas[FLASH_AREA_B_INDEX], &records[FLASH_AREA_B_INDEX]);

	if((valid[FLASH_AREA_A_INDEX] != true) && (valid[FLASH_AREA_B_INDEX] != true))
	{
		/* 两个区都失效时，只能用当前 RAM 参数重新初始化双区。 */
		Flash_BuildRecord(&current_record, 1U);
		valid[FLASH_AREA_A_INDEX] = Flash_WriteArea(&flash_areas[FLASH_AREA_A_INDEX], &current_record);
		valid[FLASH_AREA_B_INDEX] = Flash_WriteArea(&flash_areas[FLASH_AREA_B_INDEX], &current_record);
		if((valid[FLASH_AREA_A_INDEX] == true) && (valid[FLASH_AREA_B_INDEX] == true))
		{
			return true;
		}
		return false;
	}

	/* 至少有一个区有效，先找出当前可信的活动区，再得到备份区。 */
	active_index = Flash_GetActiveIndex(valid, records);
	backup_index = Flash_GetBackupIndex(active_index);

	/* SaveCount 不变时重新构建一帧，Crc 相同则表示业务参数没有变化。 */
	Flash_BuildRecord(&current_record, records[active_index].field.SaveCount);
	if(Flash_RecordIsSame(&records[active_index], &current_record) == true)
	{
		/* 参数未变化时，只在备份区无效或不同步时修复备份区。 */
		if((valid[backup_index] != true) ||
		   (Flash_RecordIsSame(&records[backup_index], &records[active_index]) != true))
		{
			return Flash_WriteArea(&flash_areas[backup_index], &records[active_index]);
		}

		return true;
	}

	/* 参数已变化时 SaveCount 加 1，先写备份区，成功后再覆盖活动区。 */
	Flash_BuildRecord(&current_record, Flash_GetNextSaveCount(records[active_index].field.SaveCount));
	if(Flash_WriteArea(&flash_areas[backup_index], &current_record) != true)
	{
		return false;
	}

	return Flash_WriteArea(&flash_areas[active_index], &current_record);
}

/*
 * 启动时自动读取 Flash 参数。
 * 判断策略：
 * 1. 先读取 A/B 两个分区并校验有效性。
 * 2. 两区都有效时，按 SaveCount 选择最新记录；若 SaveCount/Crc 不一致，则修复另一区。
 * 3. 只有一区有效时，使用有效区，并修复无效区。
 * 4. 两区都无效时，加载默认参数并重新写入双区。
 *
 * Address 是兼容旧接口保留的参数，当前读取固定检查 A/B 两个参数区。
 */
void GetFlash(uint32_t Address)
{
	struct_FLASH_Data records[FLASH_AREA_COUNT];
	uint8_t valid[FLASH_AREA_COUNT];
	uint8_t active_index;
	uint8_t backup_index;

	(void)Address;

	/* 启动时只读固定的 A/B 参数区，Address 保留给旧接口兼容。 */
	valid[FLASH_AREA_A_INDEX] = Flash_ReadArea(&flash_areas[FLASH_AREA_A_INDEX], &records[FLASH_AREA_A_INDEX]);
	valid[FLASH_AREA_B_INDEX] = Flash_ReadArea(&flash_areas[FLASH_AREA_B_INDEX], &records[FLASH_AREA_B_INDEX]);

	if((valid[FLASH_AREA_A_INDEX] != true) && (valid[FLASH_AREA_B_INDEX] != true))
	{
		/* Flash 中没有可用参数时，先加载默认值，再写回双区。 */
		Flash_LoadDefaultParam();
		Flash_Download(FLASH_AREA_A_START_ADDR, FLASH_AREA_A_END_ADDR);
		return;
	}

	/* 选择启动参数并应用到全局变量。 */
	active_index = Flash_GetActiveIndex(valid, records);
	backup_index = Flash_GetBackupIndex(active_index);

	Flash_ApplyRecord(&records[active_index]);

	/* 备份区损坏或落后时，用活动区内容修复它。 */
	if((valid[backup_index] != true) ||
	   (Flash_RecordIsSame(&records[backup_index], &records[active_index]) != true))
	{
		Flash_WriteArea(&flash_areas[backup_index], &records[active_index]);
	}
}

/* 兼容旧接口的参数帧校验函数，内部统一使用当前帧校验逻辑。 */
uint8_t FlashDatacheck(struct_FLASH_Data Buffer)
{
	return Flash_RecordIsValid(&Buffer);
}

/*
 * 写入一个完整参数区，并立即读回校验。
 * 写入成功的条件：
 * 1. 目标区擦除成功；
 * 2. 整帧 bytes 写入成功；
 * 3. 读回记录和待写记录的头、尾、SaveCount、Crc 一致。
 */
static uint8_t Flash_WriteArea(const FlashArea *area, const struct_FLASH_Data *record)
{
	struct_FLASH_Data verify_record;

	if(ServerData_EraseFlash(area->start_addr, area->end_addr) != true)
	{
		return false;
	}

	if(ServerData_WriteFlash(area->start_addr, (uint8_t *)record->bytes, sizeof(record->bytes)) != true)
	{
		return false;
	}

	memset(&verify_record, 0, sizeof(verify_record));
	ServerData_ReadFlash(area->start_addr, verify_record.bytes, sizeof(verify_record.bytes));
	return Flash_RecordIsSame(&verify_record, record);
}

/* 从指定参数区读取一帧记录，并返回其是否有效。 */
static uint8_t Flash_ReadArea(const FlashArea *area, struct_FLASH_Data *record)
{
	memset(record, 0, sizeof(*record));
	ServerData_ReadFlash(area->start_addr, record->bytes, sizeof(record->bytes));
	return Flash_RecordIsValid(record);
}

/*
 * 从 A/B 两个分区里选出当前可信的分区。
 * 只有一个区有效就用它；两个都有效时，选择 SaveCount 较新的分区。
 */
static uint8_t Flash_GetActiveIndex(const uint8_t valid[], const struct_FLASH_Data records[])
{
	if(valid[FLASH_AREA_A_INDEX] != true)
	{
		return FLASH_AREA_B_INDEX;
	}

	if(valid[FLASH_AREA_B_INDEX] != true)
	{
		return FLASH_AREA_A_INDEX;
	}

	if(records[FLASH_AREA_A_INDEX].field.SaveCount >= records[FLASH_AREA_B_INDEX].field.SaveCount)
	{
		return FLASH_AREA_A_INDEX;
	}

	return FLASH_AREA_B_INDEX;
}

/* 根据活动区下标返回另一个分区，下标只允许 A/B 两种。 */
static uint8_t Flash_GetBackupIndex(uint8_t active_index)
{
	if(active_index == FLASH_AREA_A_INDEX)
	{
		return FLASH_AREA_B_INDEX;
	}

	return FLASH_AREA_A_INDEX;
}

/* SaveCount 到最大值后从 1 重新开始，避免 0 被当作未初始化状态。 */
static uint32_t Flash_GetNextSaveCount(uint32_t save_count)
{
	if(save_count == 0xFFFFFFFFU)
	{
		return 1U;
	}

	return save_count + 1U;
}

/*
 * 判断一帧参数是否有效。
 * 这里只检查帧头、帧尾和 Crc，读区有效性和参数变化都共用这套逻辑。
 */
static uint8_t Flash_RecordIsValid(const struct_FLASH_Data *record)
{
	if((record->field.head[0] == FLASH_FRAME_HEAD0) &&
	   (record->field.head[1] == FLASH_FRAME_HEAD1) &&
	   (record->field.head[2] == FLASH_FRAME_HEAD2) &&
	   (record->field.End == FLASH_FRAME_END) &&
	   (record->field.Crc == Flash_RecordChecksum(record)))
	{
		return true;
	}

	return false;
}

static uint8_t Flash_RecordIsSame(const struct_FLASH_Data *left, const struct_FLASH_Data *right)
{
	/* 两帧都有效且累计校验一致时，认为业务参数内容相同。 */
	if((Flash_RecordIsValid(left) == true) &&
	   (Flash_RecordIsValid(right) == true) &&
	   (left->field.Crc == right->field.Crc))
	{
		return true;
	}

	return false;
}

/*
 * 计算参数帧的 Crc。
 * 校验范围从 SlaveId 开始，到 Crc 字段前一个字节结束。
 * 不包含 head，因为 head 只是同步标识；
 * 不包含 Crc 自身；
 * 不包含 End，因为 End 单独用于帧尾完整性判断。
 */
static uint8_t Flash_RecordChecksum(const struct_FLASH_Data *record)
{
	const uint8_t *payload_start = (const uint8_t *)&record->field.SlaveId;
	uint32_t payload_size = (uint32_t)((const uint8_t *)&record->field.Crc - payload_start);

	return Flash_Checksum(payload_start, payload_size);
}

/* 简单累加校验，把指定字节范围全部累加后保留低 8bit。 */
static uint8_t Flash_Checksum(const uint8_t *data, uint32_t size)
{
	uint32_t count;
	uint8_t checksum = 0U;

	for(count = 0U; count < size; count++)
	{
		checksum += data[count];
	}

	return checksum;
}

/*
 * 根据当前运行参数构建一帧 Flash 记录。
 * 先 memset 清零非常重要。
 * FlashRecordFields 中可能存在编译器对齐产生的填充字节，清零后这些字节才稳定，
 * Crc 计算和读回比较才不会受到未初始化字节影响。
 */
static void Flash_BuildRecord(struct_FLASH_Data *record, uint32_t save_count)
{
	memset(record, 0, sizeof(*record));

	record->field.head[0] = FLASH_FRAME_HEAD0;
	record->field.head[1] = FLASH_FRAME_HEAD1;
	record->field.head[2] = FLASH_FRAME_HEAD2;
	record->field.Target_Power = SystemCtx.power.Target_Power;
	record->field.Heater_Time = SystemCtx.power.Heater_Time;
	record->field.Heater_Cycle = SystemCtx.power.Heater_Cycle;
	record->field.auto_cycle = SystemCtx.comm.auto_cycle;
	record->field.SaveCount = save_count;

	record->field.Calibration_DataRes_A = SystemCtx.calibra.Cali_Res_A;
	record->field.Calibration_DataRes_B = SystemCtx.calibra.Cali_Res_B;
	record->field.Calibration_DataTemp_A = SystemCtx.calibra.Cali_Temp_A;
	record->field.Calibration_DataTemp_B = SystemCtx.calibra.Cali_Temp_B;
	record->field.Calibration_DataTemp_C = SystemCtx.calibra.Cali_Temp_C;
	record->field.Calibration_DataHumi_A = SystemCtx.calibra.Cali_Humi_A;
	record->field.Calibration_DataHumi_B = SystemCtx.calibra.Cali_Humi_B;
	record->field.Calibration_DataHumi_C = SystemCtx.calibra.Cali_Humi_C;
	record->field.Calibration_Data_R0 = SystemCtx.calibra.factory_baseline;

	if((SystemCtx.comm.AlgorithmVer == 'A') || (SystemCtx.comm.AlgorithmVer == 'B'))
	{
		record->field.Version = SystemCtx.comm.AlgorithmVer;
	}
	else
	{
		record->field.Version = 'B';
	}

	record->field.End = FLASH_FRAME_END;
	if((SystemCtx.modbus.slave_id > MODBUS_RTU_BROADCAST_ID) &&
	   (SystemCtx.modbus.slave_id <= MODBUS_RTU_MAX_SLAVE_ID))
	{
		record->field.SlaveId = SystemCtx.modbus.slave_id;
	}
	else
	{
		record->field.SlaveId = MODBUS_RTU_DEFAULT_SLAVE_ID;
	}
	record->field.Crc = Flash_RecordChecksum(record);
}

/*
 * 把有效 Flash 记录应用到运行参数。
 * 这里与 Flash_BuildRecord() 是一一对应关系：
 * Build 负责把全局变量写入 record->field；
 * Apply 负责把 record->field 写回全局变量。
 */
static void Flash_ApplyRecord(const struct_FLASH_Data *record)
{
	/* 主动上传开关保持运行时默认值，不再从 Flash 恢复。 */
	SystemCtx.power.Target_Power = record->field.Target_Power;
	SystemCtx.power.Heater_Time = record->field.Heater_Time;
	SystemCtx.power.Heater_Cycle = record->field.Heater_Cycle;
	SystemCtx.comm.auto_cycle = record->field.auto_cycle;

	SystemCtx.calibra.Cali_Res_A = record->field.Calibration_DataRes_A;
	SystemCtx.calibra.Cali_Res_B = record->field.Calibration_DataRes_B;
	SystemCtx.calibra.Cali_Temp_A = record->field.Calibration_DataTemp_A;
	SystemCtx.calibra.Cali_Temp_B = record->field.Calibration_DataTemp_B;
	SystemCtx.calibra.Cali_Temp_C = record->field.Calibration_DataTemp_C;
	SystemCtx.calibra.Cali_Humi_A = record->field.Calibration_DataHumi_A;
	SystemCtx.calibra.Cali_Humi_B = record->field.Calibration_DataHumi_B;
	SystemCtx.calibra.Cali_Humi_C = record->field.Calibration_DataHumi_C;
	SystemCtx.calibra.factory_baseline = record->field.Calibration_Data_R0;
	SystemCtx.baseline.current_baseline = SystemCtx.calibra.factory_baseline;

	if(record->field.Version == 'A')
	{
		SystemCtx.comm.AlgorithmVer = 'A';
		strcpy(SystemCtx.sys.firmware_version, FIRMWARE_VERSION_A);
	}
	else
	{
		SystemCtx.comm.AlgorithmVer = 'B';
		strcpy(SystemCtx.sys.firmware_version, FIRMWARE_VERSION_B);
	}

	if((record->field.SlaveId > MODBUS_RTU_BROADCAST_ID) &&
	   (record->field.SlaveId <= MODBUS_RTU_MAX_SLAVE_ID))
	{
		SystemCtx.modbus.slave_id = record->field.SlaveId;
	}
	else
	{
		SystemCtx.modbus.slave_id = MODBUS_RTU_DEFAULT_SLAVE_ID;
	}
}

/*
 * 两个 Flash 分区都无效时加载默认参数。
 * 默认值加载后，GetFlash() 会调用 Flash_Download() 重新写入双区，
 * 让后续启动可以直接从 Flash 恢复。
 */
static void Flash_LoadDefaultParam(void)
{
	SystemCtx.comm.send_flag = true;
	SystemCtx.calibra.factory_baseline = 100.0f;
	SystemCtx.baseline.current_baseline = SystemCtx.calibra.factory_baseline;
	SystemCtx.calibra.Cali_Temp_A = 0.00007181f;	/* 默认温度补偿系数 */
	SystemCtx.calibra.Cali_Temp_B = 0.00238796f;
	SystemCtx.calibra.Cali_Temp_C = -0.08741329f;
	SystemCtx.calibra.Cali_Res_A = 1.0f;
	SystemCtx.calibra.Cali_Res_B = 0.0f;
	SystemCtx.calibra.Cali_Humi_A = 0.0f;
	SystemCtx.calibra.Cali_Humi_B = 0.0f;
	SystemCtx.calibra.Cali_Humi_C = 0.0f;
	SystemCtx.power.Target_Power = Target_powervaul;
	SystemCtx.power.Duty = 200U;
	SystemCtx.power.Heater_Time = 500U;
	SystemCtx.power.Heater_Cycle = 3000U;
	SystemCtx.comm.auto_cycle = 1000U;
	SystemCtx.comm.AlgorithmVer = 'B';
	SystemCtx.modbus.slave_id = MODBUS_RTU_DEFAULT_SLAVE_ID;
	strcpy(SystemCtx.sys.firmware_version, FIRMWARE_VERSION_B);
}
