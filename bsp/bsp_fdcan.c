#include "bsp_fdcan.h"
#ifdef FDCAN1_DEV
extern FDCAN_HandleTypeDef hfdcan1;
FDCAN_FilterTypeDef fdcan1_filter_config[1] = {FDCAN1_FILTER_CONFIG};
FDCAN_TxHeaderTypeDef fdcan1_tx_config[1] = {FDCAN1_TX_CONFIG};
#endif
#ifdef FDCAN2_DEV
extern FDCAN_HandleTypeDef hfdcan2;
FDCAN_FilterTypeDef fdcan2_filter_config[1] = {FDCAN2_FILTER_CONFIG};
FDCAN_TxHeaderTypeDef fdcan2_tx_config[1] = {FDCAN2_TX_CONFIG};
#endif
#ifdef FDCAN3_DEV
extern FDCAN_HandleTypeDef hfdcan3;
FDCAN_FilterTypeDef fdcan3_filter_config[1] = {FDCAN3_FILTER_CONFIG};
FDCAN_TxHeaderTypeDef fdcan3_tx_config[1] = {FDCAN3_TX_CONFIG};
#endif

void bsp_fdcan_filterinit(uint8_t dev_id)
{

    switch (dev_id)
    {
#ifdef FDCAN1_DEV
    case FDCAN1_DEV:
        hfdcan1.Instance = FDCAN1;
        if (HAL_FDCAN_ConfigFilter(&hfdcan1, fdcan1_filter_config) != HAL_OK)
        {
            Error_Handler();
        }

        if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK)
        {
            Error_Handler();
        }
        if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
        {
            Error_Handler();
        }
        if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
        {
            Error_Handler();
        }
        break;
#endif
#ifdef FDCAN2_DEV
    case FDCAN2_DEV:
        hfdcan2.Instance = FDCAN2;
        if (HAL_FDCAN_Init(&hfdcan2) != HAL_OK)
        {
            Error_Handler();
        }
        if (HAL_FDCAN_ConfigFilter(&hfdcan2, fdcan2_filter_config) != HAL_OK)
        {
            Error_Handler();
        }

        if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK)
        {
            Error_Handler();
        }
        if (HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
        {
            Error_Handler();
        }
        if (HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
        {
            Error_Handler();
        }
        break;
#endif
#ifdef FDCAN3_DEV
    case FDCAN3_DEV:
        hfdcan2.Instance = FDCAN3;
        if (HAL_FDCAN_Init(&hfdcan3) != HAL_OK)
        {
            Error_Handler();
        }
        if (HAL_FDCAN_ConfigFilter(&hfdcan3, fdcan3_filter_config) != HAL_OK)
        {
            Error_Handler();
        }

        if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan3, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK)
        {
            Error_Handler();
        }
        if (HAL_FDCAN_ActivateNotification(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
        {
            Error_Handler();
        }
        if (HAL_FDCAN_Start(&hfdcan3) != HAL_OK)
        {
            Error_Handler();
        }
        break;
#endif
    default:
        return;
        break;
    }
}

void bsp_fdcan_send(uint8_t dev_id, uint32_t id, uint8_t *data, uint8_t len)
{
    {
        if (len <= 8)
        {
            len = FDCAN_DLC_BYTES_8;
        }
        else if (len <= 12)
        {
            len = FDCAN_DLC_BYTES_12;
        }
        else if (len <= 16)
        {
            len = FDCAN_DLC_BYTES_16;
        }
        else if (len <= 20)
        {
            len = FDCAN_DLC_BYTES_20;
        }
        else if (len <= 24)
        {
            len = FDCAN_DLC_BYTES_24;
        }
        else if (len <= 32)
        {
            len = FDCAN_DLC_BYTES_32;
        }
        else if (len <= 48)
        {
            len = FDCAN_DLC_BYTES_48;
        }
        else if (len <= 64)
        {
            len = FDCAN_DLC_BYTES_64;
        }
        else
        {
            len = FDCAN_DLC_BYTES_8;
        }
    }
    switch (dev_id)
    {
#ifdef FDCAN1_DEV
    case FDCAN1_DEV:
        fdcan1_tx_config[0].Identifier = id;
        fdcan1_tx_config[0].DataLength = len;
        if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, fdcan1_tx_config, data) != HAL_OK)
        {
            Error_Handler();
        }
        break;
#endif
#ifdef FDCAN2_DEV
    case FDCAN2_DEV:
        fdcan2_tx_config[0].Identifier = id;
        fdcan2_tx_config[0].DataLength = len;
        if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, fdcan2_tx_config, data) != HAL_OK)
        {
            Error_Handler();
        }
        break;
#endif
#ifdef FDCAN3_DEV
    case FDCAN3_DEV:
        fdcan3_tx_config[0].Identifier = id;
        fdcan3_tx_config[0].DataLength = len;
        if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan3, fdcan3_tx_config, data) != HAL_OK)
        {
            Error_Handler();
        }
        break;
#endif
    default:
        return;
        break;
    }
}
