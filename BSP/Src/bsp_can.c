#include "bsp_can.h"

#include "can.h"

void CAN_Init(void)
{
  // 配置过滤器
  CAN_FilterTypeDef filterConfig;
  filterConfig.FilterBank = 0;
  filterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
  filterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
  filterConfig.FilterIdHigh = 0x0000;
  filterConfig.FilterIdLow = 0x0000;
  filterConfig.FilterMaskIdHigh = 0x0000; // 过滤器配置为全通，
  filterConfig.FilterMaskIdLow = 0x0000;  // 程序内处理处理不同ID的帧
  filterConfig.FilterFIFOAssignment = CAN_RX_FIFO0; // 所有帧存入FIFO0
  filterConfig.FilterActivation = ENABLE;
  filterConfig.SlaveStartFilterBank = 14;
  HAL_CAN_ConfigFilter(&hcan1, &filterConfig);
  // 开启CAN1
  HAL_CAN_Start(&hcan1);
  // 开启接收中断
  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
}

void CAN_TransmitData(uint32_t id, uint32_t ide, uint8_t *data, uint8_t length)
{
  CAN_TxHeaderTypeDef txHeader;
  uint32_t txMailbox;
  if(ide == CAN_ID_STD) {
    txHeader.StdId = id;
  } else {
    txHeader.ExtId = id;
  }
  txHeader.IDE = ide;
  txHeader.RTR = CAN_RTR_DATA;
  txHeader.DLC = length;
  txHeader.TransmitGlobalTime = DISABLE;

  HAL_CAN_AddTxMessage(&hcan1, &txHeader, data, &txMailbox);
}

void CAN_TransmitRemote(uint32_t id, uint32_t ide)
{
  CAN_TxHeaderTypeDef txHeader;
  uint32_t txMailbox;
  if(ide == CAN_ID_STD) {
    txHeader.StdId = id;
  } else {
    txHeader.ExtId = id;
  }
  txHeader.IDE = ide;
  txHeader.RTR = CAN_RTR_REMOTE;
  txHeader.DLC = 0;
  txHeader.TransmitGlobalTime = DISABLE;

  HAL_CAN_AddTxMessage(&hcan1, &txHeader, 0, &txMailbox);
}

void CAN_ReceiveCallback(void)
{
  uint8_t rxData[8];
  CAN_RxHeaderTypeDef rxHeader;

  HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &rxHeader, rxData);

  uint32_t id = rxHeader.IDE == CAN_ID_STD ? rxHeader.StdId : rxHeader.ExtId;
  if(rxHeader.RTR == CAN_RTR_DATA) {
    // 用到CAN的各个模块的数据接收函数
  } else {
    // 用到CAN的各个模块的遥控接收函数
  }
}
