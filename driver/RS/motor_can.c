#include "motor_can.h"

uint8_t can_send(FDCAN_HandleTypeDef *hfdcanx, uint32_t id, uint8_t *data)
{
    FDCAN_TxHeaderTypeDef TxHeader = {0};
    TxHeader.Identifier = id;
    TxHeader.IdType = FDCAN_EXTENDED_ID;
    TxHeader.DataLength = 8;

    if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcanx, &TxHeader, data) != HAL_OK)
    {
        return 1;//发帧失败返回1
    }
    return 0;//发帧成功返回0
}

uint8_t fdcan_init(FDCAN_HandleTypeDef *hfdcanx)
{
    FDCAN_FilterTypeDef sFilterConfig = {0};
    
    sFilterConfig.IdType = FDCAN_EXTENDED_ID;
    sFilterConfig.FilterIndex = 0;
    sFilterConfig.FilterType = FDCAN_FILTER_MASK;
    sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    sFilterConfig.FilterID1 = 0x00000000;
    sFilterConfig.FilterID2 = 0x00000000;

    if (HAL_FDCAN_ConfigFilter(hfdcanx, &sFilterConfig) != HAL_OK)
    {
        return 1;//配置滤波器失败返回1
    }

    HAL_FDCAN_ConfigGlobalFilter(hfdcanx, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);

    if (HAL_FDCAN_Start(hfdcanx)!= HAL_OK)
    {
        return 2;//启动fdcan外设返回2
    }

    HAL_FDCAN_ActivateNotification(hfdcanx, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);

    return 0;
}