#include "i2c.h"
#include "main.h"
#include <string.h>

static struct_I2Cdata I2c_DATA;
I2C_HandleTypeDef I2cHandle;

/**
  * @brief  I2C MSP 初始化
  * @note   I2C 的时钟、复用 GPIO 和外设复位都在本模块内维护
  * @param  hi2c I2C 句柄
  * @retval None
  */
void HAL_I2C_MspInit(I2C_HandleTypeDef *hi2c)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  if(hi2c->Instance != I2C)
  {
    return;
  }

  __HAL_RCC_SYSCFG_CLK_ENABLE(); /* SYSCFG 时钟使能 */
//  __HAL_RCC_DMA_CLK_ENABLE();   /* DMA 时钟使能 */
  __HAL_RCC_I2C_CLK_ENABLE();    /* I2C 时钟使能 */
  __HAL_RCC_GPIOA_CLK_ENABLE();  /* GPIOA 时钟使能 */

  /*
   * I2C 引脚配置
   * PA3 -> I2C1_SCL
   * PA2 -> I2C1_SDA
   */
  GPIO_InitStruct.Pin       = GPIO_PIN_3 | GPIO_PIN_2;
  GPIO_InitStruct.Mode      = GPIO_MODE_AF_OD;   /* 开漏复用 */
  GPIO_InitStruct.Pull      = GPIO_PULLUP;       /* 上拉 */
  GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF12_I2C;     /* 复用到 I2C */
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* 复位 I2C，确保上电后外设状态干净。 */
  __HAL_RCC_I2C_FORCE_RESET();
  __HAL_RCC_I2C_RELEASE_RESET();

  /* 如后续改为 I2C 中断收发，可在这里打开 I2C1_IRQn。 */
//  HAL_NVIC_SetPriority(I2C1_IRQn, 0, 3);
//  HAL_NVIC_EnableIRQ(I2C1_IRQn);
}

void I2C_Init(void)
{
	/* I2C 初始化。 */
  I2cHandle.Instance             = I2C;                     /* I2C 外设 */
  I2cHandle.Init.ClockSpeed      = I2C_SPEEDCLOCK;         /* I2C 通信速度 */
  I2cHandle.Init.DutyCycle       = I2C_DUTYCYCLE;          /* I2C 占空比 */
  I2cHandle.Init.OwnAddress1     = I2C_ADDRESS;            /* I2C 地址 */
  I2cHandle.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;/* 禁止广播呼叫 */
  I2cHandle.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;  /* 允许时钟延长 */
  if(HAL_I2C_Init(&I2cHandle) != HAL_OK)
  {
    APP_ErrorHandler();
  }
//  HAL_I2C_Slave_Receive_IT(&I2cHandle, (uint8_t *)I2c_DATA.RXD, DARA_LENGTH);
}

static void i2c_Delay(void)
{
	uint8_t i;
	for(i = 0; i < 40; i++);
}

/* 发送起始信号。 */
void i2c_Start(void)
{
	/* 当 SCL 为高电平时，SDA 的下降沿表示 I2C 启动信号。 */
	I2C_SDA_1();
	I2C_SCL_1();
	i2c_Delay();
	I2C_SDA_0();
	i2c_Delay();
	I2C_SCL_0();
	i2c_Delay();
}

/* 发送停止信号。 */
void i2c_Stop(void)
{
	/* 当 SCL 为高电平时，SDA 的上升沿表示 I2C 停止信号。 */
	I2C_SDA_0();
	I2C_SCL_1();
	i2c_Delay();
	I2C_SDA_1();
	i2c_Delay();
}

/* 发送 1 个字节。 */
void i2c_SendByte(uint8_t _ucByte)
{
	uint8_t i;

	/* 先发送字节高位 bit7。 */
	for(i = 0; i < 8; i++)
	{
		if(_ucByte & 0x80)
		{
			I2C_SDA_1();
		}
		else
		{
			I2C_SDA_0();
		}
		i2c_Delay();
		I2C_SCL_1();
		i2c_Delay();
		I2C_SCL_0();
		if(i == 7)
		{
		  I2C_SDA_1(); /* 释放总线 */
		}
		_ucByte <<= 1; /* 左移一个 bit */
		i2c_Delay();
	}
}

/* 读取 1 个字节。 */
uint8_t i2c_ReadByte(void)
{
	uint8_t i;
	uint8_t value;

	/* 首先读到的是数据的 bit7。 */
	value = 0;
	for(i = 0; i < 8; i++)
	{
		value <<= 1;
		I2C_SCL_1();
		i2c_Delay();
		if(I2C_SDA_READ())
		{
			value++;
		}
		I2C_SCL_0();
		i2c_Delay();
	}
	return value;
}

/* 等待应答信号。 */
uint8_t i2c_WaitAck(void)
{
	uint8_t re;

	I2C_SDA_1(); /* CPU 释放 SDA 总线 */
	I2C_SCL_1(); /* CPU 拉高 SCL，此时器件返回 ACK 应答 */
	i2c_Delay();

	if(I2C_SDA_READ()) /* CPU 读取 SDA 口线状态 */
	{
		re = 1;
	}
	else
	{
		re = 0;
	}

	I2C_SCL_0();
	i2c_Delay();
	return re;
}

/* 发送应答信号。 */
void i2c_Ack(void)
{
	I2C_SDA_0(); /* CPU 拉低 SDA */
	i2c_Delay();
	I2C_SCL_1(); /* CPU 产生 1 个时钟 */
	i2c_Delay();
	I2C_SCL_0();
	i2c_Delay();
	I2C_SDA_1(); /* CPU 释放 SDA 总线 */
}

uint8_t i2c_CheckDevice(uint8_t _Address)
{
	uint8_t ucAck;

	if(I2C_SDA_READ() && I2C_SCL_READ())
	{
		i2c_Start(); /* 发送启动信号 */

		/* 发送设备地址和读写控制位，最低位 0 为写，1 为读。 */
		i2c_SendByte(_Address | 0);
		ucAck = i2c_WaitAck(); /* 检测设备 ACK 应答 */

		i2c_Stop(); /* 发送停止信号 */

		return ucAck;
	}
	return 1; /* I2C 总线异常 */
}

void Device_WriteData(uint8_t DeciveAddr,uint8_t *Data,int size)
{
    int count = size;
	uint8_t *pData = Data;

    i2c_Start();            /* 起始信号 */
    i2c_SendByte(DeciveAddr);/* 发送器件地址 */
    i2c_WaitAck();          /* 等待应答 */
    while(count--)
	{
		i2c_SendByte(*pData++); /* 发送数据 */
		i2c_WaitAck();          /* 等待应答 */
	}
    i2c_Stop();             /* 结束信号 */
}

void I2CRxEnable(void)
{
	memset(&I2c_DATA.RXD, 0, sizeof(I2c_DATA.RXD));

//	__HAL_I2C_ENABLE(&I2cHandle);
	HAL_I2C_Slave_Receive_IT(&I2cHandle, (uint8_t *)I2c_DATA.RXD, DARA_LENGTH);
//	HAL_NVIC_EnableIRQ(I2C1_IRQn);
}

void I2CRxDisable(void)
{
//	__HAL_I2C_DISABLE_IT(&I2cHandle, I2C_IT_BUF);
	HAL_NVIC_DisableIRQ(I2C1_IRQn);
}

void HAL_I2C_SlaveTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
  (void)hi2c;
  HAL_I2C_Slave_Receive_IT(&I2cHandle, (uint8_t *)I2c_DATA.RXD, DARA_LENGTH);
}

void HAL_I2C_SlaveRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
	(void)hi2c;
	HAL_I2C_Slave_Transmit_IT(&I2cHandle, (uint8_t *)I2c_DATA.TXD, I2CSendSzie);
}
