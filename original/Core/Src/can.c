/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    can.c
  * @brief   This file provides code for the configuration
  *          of the CAN instances.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "can.h"

/* USER CODE BEGIN 0 */

__IO CAN_t can = {0};

/* USER CODE END 0 */

CAN_HandleTypeDef hcan1;

/* CAN1 init function */
void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 14;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_4TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_1TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = DISABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

}

void HAL_CAN_MspInit(CAN_HandleTypeDef* canHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspInit 0 */

  /* USER CODE END CAN1_MspInit 0 */
    /* CAN1 clock enable */
    __HAL_RCC_CAN1_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**CAN1 GPIO Configuration
    PA11     ------> CAN1_RX
    PA12     ------> CAN1_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_11|GPIO_PIN_12;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF9_CAN1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* CAN1 interrupt Init */
    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
  /* USER CODE BEGIN CAN1_MspInit 1 */

  /* USER CODE END CAN1_MspInit 1 */
  }
}

void HAL_CAN_MspDeInit(CAN_HandleTypeDef* canHandle)
{

  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspDeInit 0 */

  /* USER CODE END CAN1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_CAN1_CLK_DISABLE();

    /**CAN1 GPIO Configuration
    PA11     ------> CAN1_RX
    PA12     ------> CAN1_TX
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_11|GPIO_PIN_12);

    /* CAN1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(CAN1_RX0_IRQn);
  /* USER CODE BEGIN CAN1_MspDeInit 1 */

  /* USER CODE END CAN1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

//-------------------------------------------------------------------------------------------------------------------
//  @brief              配置 CAN1 接收过滤器和通知
//  @return            /
//  @param             /
//  @Sample usage:     USER_CAN1_Filter_Init();
//------------------------------------------------------------------------------------------------------------------
void USER_CAN1_Filter_Init(void)
{
	// 过滤器结构体
	CAN_FilterTypeDef  filter_cfg;

	// 设置STM32的帧ID - 扩展帧格式 - 不过滤任何数据帧
	__IO uint8_t id_o, im_o; __IO uint16_t id_l, id_h, im_l, im_h;
	id_o = (0x00);
	id_h = (uint16_t)((uint16_t)id_o >> 5);								// 高3位
	id_l = (uint16_t)((uint16_t)id_o << 11) | CAN_ID_EXT; // 低5位
	im_o = (0x00);
	im_h = (uint16_t)((uint16_t)im_o >> 5);
	im_l = (uint16_t)((uint16_t)im_o << 11) | CAN_ID_EXT;

	// 过滤器参数
	filter_cfg.FilterBank = 0;                      		// 过滤器1
	filter_cfg.FilterMode = CAN_FILTERMODE_IDMASK;  		// 掩码模式
	filter_cfg.FilterScale = CAN_FILTERSCALE_32BIT; 		// 32位过滤器位宽
	filter_cfg.FilterIdHigh = id_h;               			// 过滤器标识符的高16位值
	filter_cfg.FilterIdLow = id_l;                			// 过滤器标识符的低16位值
	filter_cfg.FilterMaskIdHigh = im_h;           			// 过滤器屏蔽标识符的高16位值
	filter_cfg.FilterMaskIdLow = im_l;            			// 过滤器屏蔽标识符的低16位值
	filter_cfg.FilterFIFOAssignment = CAN_RX_FIFO0; 		// 指向过滤器的FIFO为0
	filter_cfg.FilterActivation = ENABLE;           		// 使能过滤器
	filter_cfg.SlaveStartFilterBank = 0;           		// 从过滤器配置，用来选择从过滤器的寄存器编号
	
	// 配置并自检
	while(HAL_CAN_ConfigFilter(&hcan1, &filter_cfg) != HAL_OK);
}

//-------------------------------------------------------------------------------------------------------------------
//  @brief              经 CAN1 发送命令数据
//  @return            /
//  @param             cmd 要发送的命令
//  @param             len 数据长度（字节）
//  @Sample usage:     can_SendCmd(cmd, len);
//------------------------------------------------------------------------------------------------------------------
void can_SendCmd(__IO uint8_t *cmd, uint8_t len)
{
	static uint32_t tx_box; __IO uint8_t i = 0, j = 0, k = 0, l = 0, pack_num = 0;

	// 除去ID地址和功能码后的数据长度
	j = len - 2;

	// 发送数据
	while(i < j)
	{
		// 数据个数
		k = j - i;

		// 填充缓存
		can.tx_msg.StdId = 0x00;
		can.tx_msg.ExtId = ((uint32_t)cmd[0] << 8) | (uint32_t)pack_num;
		can.tx_data[0] = cmd[1];
		can.tx_msg.IDE = CAN_ID_EXT;
		can.tx_msg.RTR = CAN_RTR_DATA;

		// 小于8字节命令
		if(k < 8)
		{
			for(l=0; l < k; l++,i++) { can.tx_data[l + 1] = cmd[i + 2]; } can.tx_msg.DLC = k + 1;
		}
		// 大于8字节命令，分包发送，每包数据最多发送8个字节
		else
		{
			for(l=0; l < 7; l++,i++) { can.tx_data[l + 1] = cmd[i + 2]; } can.tx_msg.DLC = 8;
		}

		// 发送数据
		while(HAL_CAN_AddTxMessage((&hcan1), (CAN_TxHeaderTypeDef *)(&can.tx_msg), (uint8_t *)(&can.tx_data), (&tx_box)) != HAL_OK);

		// 记录发送的第几包的数据
		++pack_num;
	}
}


//-------------------------------------------------------------------------------------------------------------------
//  @brief      		得到轮子实际速度，通过can通信
//  @return     				 
//  @param					 speed_return[4] 轮子速度实际值
//  @Sample usage:   
//-------------------------------------------------------------------------------------------------------------------
/*
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rxHeader;
    uint8_t data[8];
    HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rxHeader, data);

    if (data[1] == 0x35 && data[0] >= 1 && data[0] <= 4)
        speed_return[data[0] - 1] = (int16_t)((data[2] << 8) | data[3]);
    HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);
}
*/
/* USER CODE END 1 */

