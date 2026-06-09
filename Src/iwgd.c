#include "iwgd.h"
#include "main.h"

/* 独立看门狗句柄。 */
IWDG_HandleTypeDef IwdgHandle;

/**
  * @brief  初始化独立看门狗
  * @note   当前参数对应约 1 秒的溢出周期，主循环需周期性喂狗
  * @retval None
  */
void IWDG_Init(void)
{
	IwdgHandle.Instance = IWDG;                    /* 选择 IWDG */
  IwdgHandle.Init.Prescaler = IWDG_PRESCALER_32; /* 32 分频 */
  IwdgHandle.Init.Reload = (3000);               /* 计数器重装值 */
  if(HAL_IWDG_Init(&IwdgHandle) != HAL_OK)
  {
    APP_ErrorHandler();
  }
}

/**
  * @brief  刷新独立看门狗计数器
  * @retval None
  */
void IWDG_RestSet(void)
{
	HAL_IWDG_Refresh(&IwdgHandle);
}
