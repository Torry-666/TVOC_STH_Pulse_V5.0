#ifndef __I2C_H
#define __I2C_H

#ifdef __cplusplus
extern "C" {
#endif

#include "common.h"
#include "py32f0xx_hal.h"

//#define I2CBuffsize 50
#define DARA_LENGTH      128
#define I2CSendSzie      4
#define I2C_ADDRESS      0XD8               /* SWM 地址为 0x6C，PY32 侧使用左移 1 位后的地址 */
#define I2C_SPEEDCLOCK   10000              /* I2C 速率，当前配置为 10 kHz */
#define I2C_DUTYCYCLE    I2C_DUTYCYCLE_16_9 /* I2C 占空比配置 */

/* I2C 引脚配置
 * PA3 ------> I2C1_SCL
 * PA7 ------> I2C1_SDA
 */
#define GPIO_PORT_I2C	GPIOA			     /* GPIO 端口 */
#define I2C_SCL_PIN		GPIO_PIN_3			 /* 连接到 SCL 时钟线的 GPIO */
#define I2C_SDA_PIN		GPIO_PIN_7			 /* 连接到 SDA 数据线的 GPIO */

/* 定义读写 SCL 和 SDA 的宏。 */
#define I2C_SCL_1()     GPIO_PORT_I2C->BSRR = I2C_SCL_PIN
#define I2C_SCL_0()     GPIO_PORT_I2C->BSRR = (uint32_t)I2C_SCL_PIN << 16U
#define I2C_SDA_1()     GPIO_PORT_I2C->BSRR = I2C_SDA_PIN
#define I2C_SDA_0()     GPIO_PORT_I2C->BSRR = (uint32_t)I2C_SDA_PIN << 16U
#define I2C_SDA_READ()  (GPIO_PORT_I2C->IDR & I2C_SDA_PIN) /* 读取 SDA 线状态 */
#define I2C_SCL_READ()  (GPIO_PORT_I2C->IDR & I2C_SCL_PIN) /* 读取 SCL 线状态 */

typedef struct
{
	uint8_t RXD[DARA_LENGTH];      /* I2C 接收缓存 */
	uint8_t RealRXD[DARA_LENGTH];  /* I2C 有效接收数据缓存 */
	uint8_t TXD[I2CSendSzie];      /* I2C 发送缓存 */
	uint32_t rxcount;              /* 接收计数 */
	uint32_t txcount;              /* 发送计数 */
	uint8_t CMD;                   /* 当前命令 */
}struct_I2Cdata;

extern I2C_HandleTypeDef I2cHandle;

void I2C_Init(void);
void I2CRxEnable(void);
void I2CRxDisable(void);

void i2c_Start(void);
void i2c_Stop(void);
void i2c_SendByte(uint8_t _ucByte);
uint8_t i2c_ReadByte(void);
uint8_t i2c_WaitAck(void);
void i2c_Ack(void);
uint8_t i2c_CheckDevice(uint8_t _Address);
void Device_WriteData(uint8_t DeciveAddr,uint8_t *Data,int size);

#ifdef __cplusplus
}
#endif

#endif
