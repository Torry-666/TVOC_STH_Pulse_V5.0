#ifndef __FLASH_H
#define __FLASH_H

#ifdef __cplusplus
extern "C" {
#endif

#include "common.h"

/*
 * Flash 参数双区地址定义。
 * Area A 与 Area B 同步保存参数记录，启动时自动选择有效且较新的一份。
 * 如果其中一个区损坏，会用另一个有效区的数据重新擦写并修复损坏分区。
 */
#define OriginalDataStarAddres          ((uint32_t)0x0800D000)
#define OriginalData_FLASH_End_Addres   ((uint32_t)0x0800DFFF)
#define DataStarAddres                  ((uint32_t)0x0800E000)
#define FLASH_End_Addres                ADDR_FLASH_PAGE_7

#define FLASH_AREA_A_START_ADDR         DataStarAddres
#define FLASH_AREA_A_END_ADDR           FLASH_End_Addres
#define FLASH_AREA_B_START_ADDR         OriginalDataStarAddres
#define FLASH_AREA_B_END_ADDR           OriginalData_FLASH_End_Addres

/*
 * Flash 参数帧固定标识。
 * head 用于快速判断该 Flash 区域是否像一帧参数。
 * End 用于判断帧尾是否完整。
 * Crc 用于判断中间参数字段是否损坏。
 */
#define FLASH_FRAME_HEAD0               0xFEU
#define FLASH_FRAME_HEAD1               0xFEU
#define FLASH_FRAME_HEAD2               0x68U
#define FLASH_FRAME_END                 0x16U

#define ADDR_FLASH_PAGE_0               ((uint32_t)0x08007C80)
#define ADDR_FLASH_PAGE_1               ((uint32_t)0x08007D00)
#define ADDR_FLASH_PAGE_2               ((uint32_t)0x08007D80)
#define ADDR_FLASH_PAGE_3               ((uint32_t)0x08007E00)
#define ADDR_FLASH_PAGE_4               ((uint32_t)0x08007E80)
#define ADDR_FLASH_PAGE_5               ((uint32_t)0x08007F00)
#define ADDR_FLASH_PAGE_6               ((uint32_t)0x08007FFF)
#define ADDR_FLASH_PAGE_7               ((uint32_t)0x0800FFFF)

#define FLASH_USER_START_ADDR_Pa        0x08007D80
#define FLASH_USER_START_ADDR_Pb        0x08007E80
#define FLASH_USER_START_ADDR_PL        0x08007F80
#define FLASH_TargetDuty_ADDR           0x08008000

typedef struct
{
	uint32_t start_addr;
	uint32_t end_addr;
} FlashArea;

/*
 * Flash 保存字段视图。
 * 1. 业务代码通过 struct_FLASH_Data.field 读写各字段。
 * 2. 字段顺序就是实际写入 Flash 的帧顺序，新增字段建议加在 Crc 前。
 * 3. 构建记录前必须先 memset 清零，避免结构体填充字节影响校验。
 */
typedef struct
{
	uint8_t head[3];       				/* 帧头，固定为 FE FE 68 */
	uint8_t SlaveId;       				/* Modbus 从站地址 */
	char Version;          				/* 算法版本，取值为 'A' 或 'B' */
	uint16_t Target_Power; 				/* 加热目标功率 */
	uint16_t Heater_Time;  				/* 加热时间，单位 ms */
	uint16_t Heater_Cycle; 				/* 加热周期，单位 ms */
	uint16_t auto_cycle;   				/* 主动上传周期，单位 ms */
	uint32_t SaveCount;    				/* 保存次数，用于双区择优 */
	float Calibration_DataRes_A;        /* 电阻一致性校准系数 A */
	float Calibration_DataRes_B;        /* 电阻一致性校准系数 B */
	float Calibration_DataHumi_A;      	/* 湿度补偿系数 A */
	float Calibration_DataHumi_B;      	/* 湿度补偿系数 B */
	float Calibration_DataHumi_C;      	/* 湿度补偿系数 C */
	float Calibration_DataTemp_A;       /* 温度补偿/校准系数 A */
	float Calibration_DataTemp_B;       /* 温度补偿/校准系数 B */
	float Calibration_DataTemp_C;       /* 温度补偿/校准系数 C */
	float Calibration_Data_R0;          /* 气体算法基线 R0 */
	uint8_t Crc;           				/* 从 SlaveId 到 Crc 前一字节的累加校验 */
	uint8_t End;           				/* 帧尾，固定为 0x16 */
} FlashRecordFields;

/*
 * Flash 保存共用体。
 * field 为字段视图，构建和应用配置时使用。
 * bytes 为字节视图，整帧读写和校验时使用。
 * words 为 32bit 视图，后续如需按字写入 Flash 可直接使用。
 */
typedef union
{
	FlashRecordFields field;
	uint8_t bytes[sizeof(FlashRecordFields)];
	uint32_t words[(sizeof(FlashRecordFields) + sizeof(uint32_t) - 1U) / sizeof(uint32_t)];
} struct_FLASH_Data;

uint8_t EraseFlash(uint8_t FLASH_TYPEERASE_, uint32_t FLASH_USER_START_ADDR, uint32_t FLASH_USER_END_ADDR, uint32_t *PageError);
uint8_t WriteFlash(uint8_t FLASH_TYPEPROGRAM, uint32_t Address, uint8_t *Data, uint32_t Size);
void ReadFlash(uint32_t Address, uint8_t *Data, uint32_t Size);
uint8_t ServerData_EraseFlash(uint32_t FLASH_USER_START_ADDR, uint32_t FLASH_USER_END_ADDR);
uint8_t ServerData_WriteFlash(uint32_t Address, uint8_t *Data, uint32_t Size);
uint8_t ServerData_ReadFlash(uint32_t Address, uint8_t *Data, uint32_t Size);

uint8_t Flash_Download(uint32_t Address, uint32_t EndAddress);
void GetFlash(uint32_t Address);
uint8_t FlashDatacheck(struct_FLASH_Data Buffer);

#ifdef __cplusplus
}
#endif

#endif /* __FLASH_H */
