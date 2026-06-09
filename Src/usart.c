#include "usart.h"
#include "main.h"
#include "Modbus.h"
#include "flash.h"
#include "system_context.h"
#include "funtion.h"
#include <stdio.h>
#include <string.h>

static DMA_HandleTypeDef hdma_usart1_rx;
UART_HandleTypeDef UartHandle;

#define LEGACY_PROTO_REQ_HEAD0         0xFEU
#define LEGACY_PROTO_REQ_HEAD1         0xFEU
#define LEGACY_PROTO_REQ_HEAD2         0x68U
#define LEGACY_PROTO_REQ_ALT_HEAD1     0x00U
#define LEGACY_PROTO_REQ_ALT_HEAD2     0x78U
#define LEGACY_PROTO_RESP_HEAD         0x68U
#define LEGACY_PROTO_FRAME_END         0x16U
#define LEGACY_PROTO_ACK_DATA          0x61U
#define LEGACY_PROTO_ACK_CALI          0x42U
#define LEGACY_PROTO_ACK_ORIGINAL_PARAM 0x48U
#define LEGACY_PROTO_ACK_BASELINE_CALI  0x49U
#define LEGACY_PROTO_MIN_FRAME_SIZE    5U
#define LEGACY_PROTO_ALT_FRAME_SIZE    9U
#define LEGACY_PROTO_CALI_TEXT_SIZE    160U
#define USART_TX_QUEUE_DEPTH           4U
#define USART_TX_MAX_FRAME_SIZE        MODBUS_RTU_TX_BUFFER_SIZE

/*
 * 旧私有串口协议使用的接收缓冲区。
 * 当前已经切到 Modbus RTU 框架，旧协议入口仅作兼容保留。
 * 这里继续保留本文件私有 rx_buffer，供旧协议入口参考。
 */
static uint8_t rx_buffer[BUFFERSIZE];
static volatile uint16_t rx_length = 0U;
static volatile uint8_t rx_complete = FALSE;
static uint8_t tx_queue[USART_TX_QUEUE_DEPTH][USART_TX_MAX_FRAME_SIZE];
static uint16_t tx_queue_length[USART_TX_QUEUE_DEPTH];
static volatile uint8_t tx_queue_head = 0U;
static volatile uint8_t tx_queue_tail = 0U;
static volatile uint8_t tx_queue_count = 0U;
static volatile uint8_t tx_queue_active = FALSE;

static uint8_t LegacyProtocol_IsCandidateFrame(const uint8_t *frame, uint16_t length);
static uint8_t LegacyProtocol_CalcChecksum(const uint8_t *data, uint16_t length);
static void LegacyProtocol_HandleFrame(const uint8_t *frame, uint16_t length);
static void LegacyProtocol_SendCalibrationText(void);
static void LegacyProtocol_SendText(const char *text);
static void LegacyProtocol_RestoreOriginalParam(void);
static void LegacyProtocol_StartBaselineCalibration(void);
static void LegacyProtocol_WriteU16BE(uint8_t *dst, uint16_t value);
static void LegacyProtocol_WriteS16BE(uint8_t *dst, int16_t value);
static uint16_t LegacyProtocol_ClampU16(float value);
static int16_t LegacyProtocol_ClampS16(float value);
static void USART_TryStartQueuedTransmit(void);

/**
  * @brief  USART1 MSP 初始化
  * @note   USART1 的 GPIO、DMA 与 NVIC 都集中放在串口模块内维护
  * @param  huart UART 句柄
  * @retval None
  */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
	GPIO_InitTypeDef GPIO_InitStruct = {0};

	if(huart->Instance != USART1)
	{
		return;
	}

	/* USART1 时钟、GPIO 时钟与 DMA 时钟使能。 */
	__HAL_RCC_USART1_CLK_ENABLE();
	__HAL_RCC_GPIOB_CLK_ENABLE();
	__HAL_RCC_DMA_CLK_ENABLE();

	/* PB6 -> USART1_TX，PB7 -> USART1_RX。 */
	GPIO_InitStruct.Pin       = GPIO_PIN_6 | GPIO_PIN_7;
	GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
	GPIO_InitStruct.Pull      = GPIO_PULLUP;
	GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
	GPIO_InitStruct.Alternate = GPIO_AF0_USART1;
	HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

	/* USART1_RX 使用 DMA 循环接收，Modbus 通过 IDLE 中断截取一帧。 */
	hdma_usart1_rx.Instance                 = DMA1_Channel3;
	hdma_usart1_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY;
	hdma_usart1_rx.Init.PeriphInc           = DMA_PINC_DISABLE;
	hdma_usart1_rx.Init.MemInc              = DMA_MINC_ENABLE;
	hdma_usart1_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
	hdma_usart1_rx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
	hdma_usart1_rx.Init.Mode                = DMA_CIRCULAR;
	hdma_usart1_rx.Init.Priority            = DMA_PRIORITY_LOW;
	if(HAL_DMA_Init(&hdma_usart1_rx) != HAL_OK)
	{
		APP_ErrorHandler();
	}
	__HAL_LINKDMA(huart, hdmarx, hdma_usart1_rx);

	/* USART1 RX DMA 请求映射到当前使用的 DMA 通道。 */
	HAL_SYSCFG_DMA_Req(0x060000);

	HAL_NVIC_SetPriority(USART1_IRQn, 0, 1);
	HAL_NVIC_EnableIRQ(USART1_IRQn);

	HAL_NVIC_SetPriority(DMA1_Channel2_3_IRQn, 1, 1);
	HAL_NVIC_EnableIRQ(DMA1_Channel2_3_IRQn);
}

/**
  * @brief  USART1 初始化
  * @note   Modbus 协议层已经移到 Modbus.c，这里只负责串口外设初始化
  * @param  None
  * @retval None
  */
void USART_Init(void)
{
	/* 当前 Modbus RTU 默认串口参数为 115200-8-N-1。 */
	tx_queue_head = 0U;
	tx_queue_tail = 0U;
	tx_queue_count = 0U;
	tx_queue_active = FALSE;
	memset(tx_queue_length, 0, sizeof(tx_queue_length));

	UartHandle.Instance        = USART1;
	UartHandle.Init.BaudRate   = 115200;
	UartHandle.Init.WordLength = UART_WORDLENGTH_8B;
	UartHandle.Init.StopBits   = UART_STOPBITS_1;
	UartHandle.Init.Parity     = UART_PARITY_NONE;
	UartHandle.Init.HwFlowCtl  = UART_HWCONTROL_NONE;
	UartHandle.Init.Mode       = UART_MODE_TX_RX;

	if(HAL_UART_Init(&UartHandle) != HAL_OK)
	{
		APP_ErrorHandler();
	}

	/* Modbus RTU 使用 DMA + UART 空闲中断判定一帧结束。 */
	Modbus_RTU_Init();
	__HAL_UART_ENABLE_IT(&UartHandle, UART_IT_IDLE);
}

uint8_t USART_QueueTransmit(const uint8_t *data, uint16_t length)
{
	uint32_t primask;
	uint8_t should_kick = FALSE;
	uint8_t slot_index;

	if((data == NULL) || (length == 0U) || (length > USART_TX_MAX_FRAME_SIZE))
	{
		return FALSE;
	}

	primask = __get_PRIMASK();
	__disable_irq();

	if(tx_queue_count >= USART_TX_QUEUE_DEPTH)
	{
		__set_PRIMASK(primask);
		return FALSE;
	}

	slot_index = tx_queue_tail;
	memcpy(tx_queue[slot_index], data, length);
	tx_queue_length[slot_index] = length;
	tx_queue_tail++;
	if(tx_queue_tail >= USART_TX_QUEUE_DEPTH)
	{
		tx_queue_tail = 0U;
	}
	tx_queue_count++;

	if(tx_queue_active == FALSE)
	{
		should_kick = TRUE;
	}

	__set_PRIMASK(primask);

	if(should_kick == TRUE)
	{
		USART_TryStartQueuedTransmit();
	}

	return TRUE;
}

/**
  * @brief  UART 错误回调
  * @note   出现错误后重新打开 Modbus DMA 接收，避免串口停在异常状态
  * @param  huart UART 句柄
  * @retval None
  */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if(huart->Instance == USART1)
	{
		Modbus_RTU_RestartReceive();
		USART_TryStartQueuedTransmit();
	}
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
	uint32_t primask;

	if(huart->Instance != USART1)
	{
		return;
	}

	primask = __get_PRIMASK();
	__disable_irq();

	if(tx_queue_count > 0U)
	{
		tx_queue_head++;
		if(tx_queue_head >= USART_TX_QUEUE_DEPTH)
		{
			tx_queue_head = 0U;
		}
		tx_queue_count--;
	}

	tx_queue_active = FALSE;

	__set_PRIMASK(primask);

	USART_TryStartQueuedTransmit();
}

/**
  * @brief  UART 空闲帧回调
  * @note   HAL/中断层检测到 IDLE 后进入这里，认为一帧 RTU 数据接收完成
  * @param  huart UART 句柄
  * @retval None
  */
void HAL_UART_IdleFrameDetectCpltCallback(UART_HandleTypeDef *huart)
{
	uint16_t length;

	if(huart->Instance != USART1)
	{
		return;
	}

	__HAL_UART_CLEAR_IDLEFLAG(&UartHandle);
	HAL_UART_DMAStop(&UartHandle);

	/* DMA 剩余计数等于未写入数量，缓冲区大小减去剩余计数即为本帧长度。 */
	length = (uint16_t)(MODBUS_RTU_RX_BUFFER_SIZE - __HAL_DMA_GET_COUNTER(UartHandle.hdmarx));
	if(LegacyProtocol_IsCandidateFrame(SystemCtx.modbus.dma_rx_buffer, length) == TRUE)
	{
		if(length > BUFFERSIZE)
		{
			length = BUFFERSIZE;
		}
		memcpy(rx_buffer, SystemCtx.modbus.dma_rx_buffer, length);
		rx_length = length;
		rx_complete = TRUE;
	}
	else
	{
		Modbus_RTU_OnIdleFrame(length);
	}

	/* 无论本帧是否有效，都立即重新打开 DMA，准备接收下一帧。 */
	Modbus_RTU_RestartReceive();
}

/**
  * @brief  轮询处理旧版私有串口协议
  * @retval None
  */
void USART_LegacyProtocolPoll(void)
{
	uint16_t frame_length;

	USART_TryStartQueuedTransmit();

	if(rx_complete == FALSE)
	{
		return;
	}

	frame_length = rx_length;
	rx_complete = FALSE;
	rx_length = 0U;

	LegacyProtocol_HandleFrame(rx_buffer, frame_length);
}

/**
  * @brief  通过旧版私有协议发送气体数据帧
  * @param  eco2 eCO2，单位 ppm
  * @param  ech2o 甲醛，按 0.001 缩放发送
  * @param  tvoc TVOC，按 0.001 缩放发送
  * @param  tempcomp 温度补偿值，按 0.01 缩放发送
  * @param  humicomp 湿度补偿值，按 0.01 缩放发送
  * @retval None
  */
void Gas_Data(float eco2, float ech2o, float tvoc, float tempcomp, float humicomp)
{
	struct_sendGasData frame;
	uint8_t *bytes = (uint8_t *)&frame;

	memset(&frame, 0, sizeof(frame));
	frame.head = LEGACY_PROTO_REQ_HEAD0;
	frame.level = SystemCtx.gas.level;
	frame.alarm = SystemCtx.gas.alarm;

	LegacyProtocol_WriteU16BE(frame.gas, LegacyProtocol_ClampU16(eco2));
	LegacyProtocol_WriteU16BE(frame.gas2, LegacyProtocol_ClampU16(ech2o * 1000.0f));
	LegacyProtocol_WriteU16BE(frame.gas3, LegacyProtocol_ClampU16(tvoc * 1000.0f));
	LegacyProtocol_WriteS16BE(frame.TEMP, LegacyProtocol_ClampS16(tempcomp * 100.0f));
	LegacyProtocol_WriteU16BE(frame.HUMI, LegacyProtocol_ClampU16(humicomp * 100.0f));

	frame.Crc = LegacyProtocol_CalcChecksum(&bytes[1], (uint16_t)(sizeof(frame) - 3U));
	frame.END = LEGACY_PROTO_FRAME_END;

	(void)USART_QueueTransmit(bytes, (uint16_t)sizeof(frame));
}

/* 判断当前帧是否可能属于旧版私有协议。 */
static uint8_t LegacyProtocol_IsCandidateFrame(const uint8_t *frame, uint16_t length)
{
	if((frame == NULL) || (length < LEGACY_PROTO_MIN_FRAME_SIZE))
	{
		return FALSE;
	}

	/*
	 * 兼容两种旧版请求帧：
	 * 1. FE 00 78 CMD 00 00 00 00 CS
	 * 2. 固定 9 字节短帧，当前工程里仅用它的命令字节做兼容入口判断。
	 */

	if((length == LEGACY_PROTO_ALT_FRAME_SIZE) &&
	   (frame[0] == LEGACY_PROTO_REQ_HEAD0) &&
	   (frame[1] == LEGACY_PROTO_REQ_ALT_HEAD1) &&
	   (frame[2] == LEGACY_PROTO_REQ_ALT_HEAD2))
	{
		return TRUE;
	}

	return FALSE;
}

/* 旧版私有协议使用简单累加校验。 */
static uint8_t LegacyProtocol_CalcChecksum(const uint8_t *data, uint16_t length)
{
	uint16_t i;
	uint8_t checksum = 0U;

	if(data == NULL)
	{
		return 0U;
	}

	for(i = 0U; i < length; i++)
	{
		checksum = (uint8_t)(checksum + data[i]);
	}

	return checksum;
}

/* 处理一帧旧版私有协议请求。 */
static void LegacyProtocol_HandleFrame(const uint8_t *frame, uint16_t length)
{
	if(LegacyProtocol_IsCandidateFrame(frame, length) == FALSE)
	{
		return;
	}

	switch(frame[3])
	{
		case LEGACY_PROTO_ACK_DATA:
			/* 问答模式下读取气体数据，并停止后续自动上传。 */
			SystemCtx.comm.auto_flag = FALSE;
			Gas_Data(SystemCtx.gas.eCO2,
			         SystemCtx.gas.eCH2O,
			         SystemCtx.gas.TVOC1_1,
			         SystemCtx.temp_humi.tempcomp,
			         SystemCtx.temp_humi.humicomp);
			break;
		case LEGACY_PROTO_ACK_CALI:
			LegacyProtocol_SendCalibrationText();
			break;
		case LEGACY_PROTO_ACK_ORIGINAL_PARAM:
			LegacyProtocol_RestoreOriginalParam();
			break;
		case LEGACY_PROTO_ACK_BASELINE_CALI:
			LegacyProtocol_StartBaselineCalibration();
			break;
		default:
			break;
	}
}

/* 按大端序写入无符号 16 位数。 */
/* 兼容旧版校准参数查询，按历史文本格式返回当前标定数据。 */
static void LegacyProtocol_SendCalibrationText(void)
{
	char ack[LEGACY_PROTO_CALI_TEXT_SIZE];
	int length;

	length = snprintf(ack,
	                  sizeof(ack),
	                  "TA=%.5f,TB=%.5f,TC =%.5f,L=%.5f,HA=%.5f,HB=%.5f,HC=%.5f,R0=%.5f,XA=%.5f,XB=%.5f\r\n",
	                  SystemCtx.calibra.Cali_Temp_A,
	                  SystemCtx.calibra.Cali_Temp_B,
	                  SystemCtx.calibra.Cali_Temp_C,
	                  SystemCtx.calibra.factory_baseline,
	                  SystemCtx.calibra.Cali_Humi_A,
	                  SystemCtx.calibra.Cali_Humi_B,
	                  SystemCtx.calibra.Cali_Humi_C,
	                  SystemCtx.calibra.factory_baseline,
	                  SystemCtx.calibra.Cali_Res_A,
	                  SystemCtx.calibra.Cali_Res_B);
	if(length <= 0)
	{
		return;
	}

	if(length >= (int)sizeof(ack))
	{
		length = (int)sizeof(ack) - 1;
	}

	(void)USART_QueueTransmit((const uint8_t *)ack, (uint16_t)length);
}

/* 按大端序写入无符号 16 位数。 */
/* 发送旧协议短文本应答。 */
static void LegacyProtocol_SendText(const char *text)
{
	uint16_t length;

	if(text == NULL)
	{
		return;
	}

	length = (uint16_t)strlen(text);
	if(length == 0U)
	{
		return;
	}

	(void)USART_QueueTransmit((const uint8_t *)text, length);
}

/* 保留旧版恢复出厂命令的原始调用顺序。 */
static void LegacyProtocol_RestoreOriginalParam(void)
{
	SystemCtx.calibra.factory_baseline = 100.0f;
	SystemCtx.baseline.current_baseline = SystemCtx.calibra.factory_baseline;
	(void)Flash_Download(DataStarAddres, FLASH_End_Addres);
	LegacyProtocol_SendText("Set OK");
}

/* 把旧版基线校准命令映射到当前基线校准状态机。 */
static void LegacyProtocol_StartBaselineCalibration(void)
{
	LegacyProtocol_SendText("OK");

	memset(SystemCtx.baseline.calibration_res_samples,
	       0,
	       sizeof(SystemCtx.baseline.calibration_res_samples));
	SystemCtx.baseline.calibration_elapsed_seconds = 0U;
	SystemCtx.baseline.calibration_res_average = 0.0f;
	SystemCtx.baseline.calibration_res_sum = 0.0f;
	SystemCtx.baseline.calibration_active = TRUE;
	SystemCtx.baseline.save_to_flash_on_complete = TRUE;
}

static void LegacyProtocol_WriteU16BE(uint8_t *dst, uint16_t value)
{
	if(dst == NULL)
	{
		return;
	}

	dst[0] = (uint8_t)(value >> 8);
	dst[1] = (uint8_t)(value & 0x00FFU);
}

/* 按大端序写入有符号 16 位数。 */
static void LegacyProtocol_WriteS16BE(uint8_t *dst, int16_t value)
{
	LegacyProtocol_WriteU16BE(dst, (uint16_t)value);
}

/* 把浮点值钳位到 uint16 取值范围。 */
static uint16_t LegacyProtocol_ClampU16(float value)
{
	if(value <= 0.0f)
	{
		return 0U;
	}

	if(value >= 65535.0f)
	{
		return 0xFFFFU;
	}

	return (uint16_t)(value + 0.5f);
}

/* 把浮点值钳位到 int16 取值范围。 */
static int16_t LegacyProtocol_ClampS16(float value)
{
	if(value <= -32768.0f)
	{
		return (int16_t)-32768;
	}

	if(value >= 32767.0f)
	{
		return (int16_t)32767;
	}

	if(value >= 0.0f)
	{
		return (int16_t)(value + 0.5f);
	}

	return (int16_t)(value - 0.5f);
}

static void USART_TryStartQueuedTransmit(void)
{
	uint32_t primask;
	uint8_t slot_index;
	uint16_t length;

	if(UartHandle.Instance != USART1)
	{
		return;
	}

	primask = __get_PRIMASK();
	__disable_irq();

	if((tx_queue_active == TRUE) || (tx_queue_count == 0U))
	{
		__set_PRIMASK(primask);
		return;
	}

	slot_index = tx_queue_head;
	length = tx_queue_length[slot_index];
	tx_queue_active = TRUE;

	__set_PRIMASK(primask);

	if(HAL_UART_Transmit_IT(&UartHandle, tx_queue[slot_index], length) != HAL_OK)
	{
		primask = __get_PRIMASK();
		__disable_irq();
		tx_queue_active = FALSE;
		__set_PRIMASK(primask);
	}
}
