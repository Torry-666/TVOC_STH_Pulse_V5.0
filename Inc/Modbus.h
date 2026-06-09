#ifndef __MODBUS_H
#define __MODBUS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "common.h"

/* Modbus RTU 基础配置。 */
#define MODBUS_RTU_DEFAULT_SLAVE_ID      0x01U
#define MODBUS_RTU_BROADCAST_ID          0x00U
#define MODBUS_RTU_MAX_SLAVE_ID          0xF7U
#define MODBUS_RTU_RX_BUFFER_SIZE        256U
#define MODBUS_RTU_TX_BUFFER_SIZE        256U
#define MODBUS_RTU_MIN_FRAME_SIZE        4U
#define MODBUS_RTU_CRC_SIZE              2U
#define MODBUS_HOLDING_REGISTER_COUNT    64U

/* 支持的保持寄存器功能码。 */
#define MODBUS_FUNC_READ_HOLDING_REGS    0x03U
#define MODBUS_FUNC_WRITE_SINGLE_REG     0x06U
#define MODBUS_FUNC_WRITE_MULTI_REGS     0x10U

/* Modbus 异常码。 */
#define MODBUS_EX_ILLEGAL_FUNCTION       0x01U
#define MODBUS_EX_ILLEGAL_DATA_ADDRESS   0x02U
#define MODBUS_EX_ILLEGAL_DATA_VALUE     0x03U
#define MODBUS_EX_SLAVE_DEVICE_FAILURE   0x04U

/* 寄存器映射。float/uint32 会按映射规则拆成 16bit 数据返回。 */
#define MODBUS_REG_SYS_BASE              0x0001U /* 系统寄存器起始地址 */
#define MODBUS_REG_SYS_SLAVE_ID          0x0001U /* 对应 SystemCtx.modbus.slave_id，当前 Modbus 从站地址 */
#define MODBUS_REG_SYS_SEND_FLAG         0x0002U /* 对应 SystemCtx.comm.send_flag，主动上报使能标志 */
#define MODBUS_REG_SYS_SENSOR_MODEL      0x0003U /* 对应 SystemCtx.sys.sensor_model，供上位机识别传感器型号 */

/* 客户读取寄存器。温度读值按 (temp + 40) * 100 返回。 */
#define MODBUS_REG_CLIENT_LEVEL          0x1001U /* 对应 SystemCtx.gas.level，空气质量等级 */
#define MODBUS_REG_CLIENT_ALARM          0x1002U /* 对应 SystemCtx.gas.alarm，故障/报警位 */
#define MODBUS_REG_CLIENT_TVOC           0x1003U /* 对应 SystemCtx.gas.TVOC1_1，读值按 1000 倍缩放 */
#define MODBUS_REG_CLIENT_ECO2           0x1004U /* 对应 SystemCtx.gas.eCO2，读值按 1 倍缩放 */
#define MODBUS_REG_CLIENT_ECH2O          0x1005U /* 对应 SystemCtx.gas.eCH2O，读值按 1000 倍缩放 */
#define MODBUS_REG_CLIENT_TEMP           0x1006U /* 对应 SystemCtx.temp_humi.tempcomp，读值为 (tempcomp + 40) * 100 */
#define MODBUS_REG_CLIENT_HUMI           0x1007U /* 对应 SystemCtx.temp_humi.humicomp，读值按 100 倍缩放 */
#define MODBUS_REG_CLIENT_COMRES         0x1008U /* 对应 SystemCtx.adc.comp_MEMS_Res，读值按 10 倍缩放 */
#define MODBUS_REG_CLIENT_RES            0x1009U /* 对应 SystemCtx.adc.MEMS_Res，读值按 10 倍缩放 */
#define MODBUS_REG_CLIENT_POWER          0x100AU /* 对应 SystemCtx.power.Heater_Power，读值按 100 倍缩放 */
#define MODBUS_REG_CLIENT_VH             0x100BU /* 对应 SystemCtx.power.Heater_Volt，读值按 100 倍缩放 */
#define MODBUS_REG_CLIENT_BASELINE       0x100CU /* 对应 SystemCtx.baseline.current_baseline，当前算法基线 */
#define MODBUS_REG_CLIENT_HEATER_TIME    0x100DU /* 对应 SystemCtx.power.Heater_Time，加热时间，单位 ms */
#define MODBUS_REG_CLIENT_HEATER_CYCLE   0x100EU /* 对应 SystemCtx.power.Heater_Cycle，加热周期，单位 ms */

/* 内部测试寄存器，主要给调试/标定工具读取。 */
#define MODBUS_REG_SYS_SENSOR_MODEL      0x2001U /* 对应 SystemCtx.sys.sensor_model，供上位机识别传感器型号 */
#define MODBUS_REG_TEST_MEMS_RES         0x2002U /* 对应 SystemCtx.adc.MEMS_Res，读值按 10 倍缩放 */
#define MODBUS_REG_TEST_TEMP             0x2003U /* 对应 SystemCtx.temp_humi.temp，读值为 (temp + 40) * 100 */
#define MODBUS_REG_TEST_HUMI             0x2004U /* 对应 SystemCtx.temp_humi.humi，读值按 100 倍缩放 */
#define MODBUS_REG_TEST_TVOC             0x2005U /* 对应 SystemCtx.gas.TVOC1_1，读值按 1000 倍缩放 */
#define MODBUS_REG_TEST_COMP_MEMS_RES    0x2006U /* 对应 SystemCtx.adc.comp_MEMS_Res，读值按 1 倍缩放 */
#define MODBUS_REG_TEST_POWER_VALUE      0x2007U /* 对应 SystemCtx.power.Heater_Power，读值按 100 倍缩放 */
#define MODBUS_REG_TEST_POWER_VOLT       0x2008U /* 对应 SystemCtx.power.Heater_Volt，读值按 100 倍缩放 */
#define MODBUS_REG_TEST_POWER_TARGET     0x2009U /* 对应 SystemCtx.power.Target_Power，目标功率设定值 */
#define MODBUS_REG_TEST_POWER_DUTY       0x200AU /* 对应 SystemCtx.power.Duty，当前 PWM 占空比 */
#define MODBUS_REG_TEST_POWER_AUTO_CYCLE 0x200BU /* 对应 SystemCtx.comm.auto_cycle，主动上报周期 */

/* 标定读取寄存器，直接返回 float 的高/低 16bit 字。 */
#define MODBUS_REG_CALI_MEMS_RES_HI      0x3001U /* 对应 SystemCtx.adc.MEMS_Res 的高 16bit */
#define MODBUS_REG_CALI_MEMS_RES_LO      0x3002U /* 对应 SystemCtx.adc.MEMS_Res 的低 16bit */
#define MODBUS_REG_CALI_TEMP_HI          0x3003U /* 对应 SystemCtx.temp_humi.temp 的高 16bit */
#define MODBUS_REG_CALI_TEMP_LO          0x3004U /* 对应 SystemCtx.temp_humi.temp 的低 16bit */
#define MODBUS_REG_CALI_HUMI_HI          0x3005U /* 对应 SystemCtx.temp_humi.humi 的高 16bit */
#define MODBUS_REG_CALI_HUMI_LO          0x3006U /* 对应 SystemCtx.temp_humi.humi 的低 16bit */

/* Flash 保存参数寄存器，从 0xF001 开始。 */
#define MODBUS_REG_FLASH_BASE            0xF001U /* Flash 配置寄存器起始地址 */
#define MODBUS_REG_FLASH_SLAVE_ID        0xF001U /* 对应 SystemCtx.modbus.slave_id，保存到 Flash 的从站地址 */
#define MODBUS_REG_FLASH_ALGORITHM_VER   0xF002U /* 对应 SystemCtx.comm.AlgorithmVer，算法版本字符 */
#define MODBUS_REG_FLASH_TARGET_POWER    0xF003U /* 对应 SystemCtx.power.Target_Power，保存到 Flash 的目标功率 */
#define MODBUS_REG_FLASH_HEATER_TIME     0xF004U /* 对应 SystemCtx.power.Heater_Time，保存到 Flash 的加热时间 */
#define MODBUS_REG_FLASH_HEATER_CYCLE    0xF005U /* 对应 SystemCtx.power.Heater_Cycle，保存到 Flash 的加热周期 */
#define MODBUS_REG_FLASH_AUTO_CYCLE      0xF006U /* 对应 SystemCtx.comm.auto_cycle，保存到 Flash 的主动上报周期 */
#define MODBUS_REG_FLASH_RES_A_HI        0xF007U /* 对应 SystemCtx.calibra.Cali_Res_A 的高 16bit */
#define MODBUS_REG_FLASH_RES_A_LO        0xF008U /* 对应 SystemCtx.calibra.Cali_Res_A 的低 16bit */
#define MODBUS_REG_FLASH_RES_B_HI        0xF009U /* 对应 SystemCtx.calibra.Cali_Res_B 的高 16bit */
#define MODBUS_REG_FLASH_RES_B_LO        0xF00AU /* 对应 SystemCtx.calibra.Cali_Res_B 的低 16bit */
#define MODBUS_REG_FLASH_HUMI_A_HI       0xF00BU /* 对应 SystemCtx.calibra.Cali_Humi_A 的高 16bit */
#define MODBUS_REG_FLASH_HUMI_A_LO       0xF00CU /* 对应 SystemCtx.calibra.Cali_Humi_A 的低 16bit */
#define MODBUS_REG_FLASH_HUMI_B_HI       0xF00DU /* 对应 SystemCtx.calibra.Cali_Humi_B 的高 16bit */
#define MODBUS_REG_FLASH_HUMI_B_LO       0xF00EU /* 对应 SystemCtx.calibra.Cali_Humi_B 的低 16bit */
#define MODBUS_REG_FLASH_HUMI_C_HI       0xF00FU /* 对应 SystemCtx.calibra.Cali_Humi_C 的高 16bit */
#define MODBUS_REG_FLASH_HUMI_C_LO       0xF010U /* 对应 SystemCtx.calibra.Cali_Humi_C 的低 16bit */
#define MODBUS_REG_FLASH_TEMP_A_HI       0xF011U /* 对应 SystemCtx.calibra.Cali_Temp_A 的高 16bit */
#define MODBUS_REG_FLASH_TEMP_A_LO       0xF012U /* 对应 SystemCtx.calibra.Cali_Temp_A 的低 16bit */
#define MODBUS_REG_FLASH_TEMP_B_HI       0xF013U /* 对应 SystemCtx.calibra.Cali_Temp_B 的高 16bit */
#define MODBUS_REG_FLASH_TEMP_B_LO       0xF014U /* 对应 SystemCtx.calibra.Cali_Temp_B 的低 16bit */
#define MODBUS_REG_FLASH_TEMP_C_HI       0xF015U /* 对应 SystemCtx.calibra.Cali_Temp_C 的高 16bit */
#define MODBUS_REG_FLASH_TEMP_C_LO       0xF016U /* 对应 SystemCtx.calibra.Cali_Temp_C 的低 16bit */
#define MODBUS_REG_FLASH_R0_HI           0xF017U /* 对应 SystemCtx.calibra.factory_baseline 的高 16bit */
#define MODBUS_REG_FLASH_R0_LO           0xF018U /* 对应 SystemCtx.calibra.factory_baseline 的低 16bit */

/* Modbus RTU 运行上下文。 */
typedef struct
{
	uint8_t slave_id;
	uint8_t dma_rx_buffer[MODBUS_RTU_RX_BUFFER_SIZE];
	uint8_t frame_buffer[MODBUS_RTU_RX_BUFFER_SIZE];
	uint8_t tx_buffer[MODBUS_RTU_TX_BUFFER_SIZE];
	uint16_t holding_registers[MODBUS_HOLDING_REGISTER_COUNT];
	uint16_t frame_length;
	uint16_t tx_length;
	volatile uint8_t frame_ready;
	uint16_t crc_error_count;
	uint16_t length_error_count;
	uint16_t overflow_count;
} ModbusRtuContext;

void Modbus_RTU_Init(void);
void Modbus_RTU_RestartReceive(void);
void Modbus_RTU_OnIdleFrame(uint16_t length);
void Modbus_RTU_Poll(void);
void Modbus_RTU_SetSlaveId(uint8_t slave_id);
uint8_t Modbus_RTU_GetSlaveId(void);
uint8_t Modbus_ReadRegister(uint16_t address, uint16_t *value);
uint8_t Modbus_WriteRegister(uint16_t address, uint16_t value);

#ifdef __cplusplus
}
#endif

#endif /* __MODBUS_H */
