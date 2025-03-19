#ifndef BSP_FDCAN_H
#define BSP_FDCAN_H
#include "main.h"
#include "fdcan.h"
#include "stdint.h"

#define FDCAN_DEFAULT_CONFIG 0
#define FDCAN1_DEV 1
#define FDCAN2_DEV 2
// #define FDCAN3_DEV 3

#ifdef FDCAN1_DEV
#define FDCAN1_FILTER_CONFIG                     \
    {                                            \
        .IdType = FDCAN_STANDARD_ID,             \
        .FilterIndex = 0,                        \
        .FilterType = FDCAN_FILTER_MASK,         \
        .FilterConfig = FDCAN_FILTER_TO_RXFIFO0, \
        .FilterID1 = 0x00,                       \
        .FilterID2 = 0x00,                       \
    }
#define FDCAN1_TX_CONFIG                          \
    {                                             \
        .Identifier = FDCAN_DEFAULT_CONFIG,       \
        .IdType = FDCAN_STANDARD_ID,              \
        .TxFrameType = FDCAN_DATA_FRAME,          \
        .DataLength = FDCAN_DEFAULT_CONFIG,       \
        .ErrorStateIndicator = FDCAN_ESI_ACTIVE,  \
        .BitRateSwitch = FDCAN_BRS_OFF,           \
        .FDFormat = FDCAN_CLASSIC_CAN,            \
        .TxEventFifoControl = FDCAN_NO_TX_EVENTS, \
        .MessageMarker = 0,                       \
    }
#endif
#ifdef FDCAN2_DEV
#define FDCAN2_FILTER_CONFIG                     \
    {                                            \
        .IdType = FDCAN_STANDARD_ID,             \
        .FilterIndex = 0,                        \
        .FilterType = FDCAN_FILTER_MASK,         \
        .FilterConfig = FDCAN_FILTER_TO_RXFIFO0, \
        .FilterID1 = 0x00,                       \
        .FilterID2 = 0x00,                       \
    }
#define FDCAN2_TX_CONFIG                          \
    {                                             \
        .Identifier = FDCAN_DEFAULT_CONFIG,       \
        .IdType = FDCAN_STANDARD_ID,              \
        .TxFrameType = FDCAN_DATA_FRAME,          \
        .DataLength = FDCAN_DEFAULT_CONFIG,       \
        .ErrorStateIndicator = FDCAN_ESI_ACTIVE,  \
        .BitRateSwitch = FDCAN_BRS_OFF,           \
        .FDFormat = FDCAN_CLASSIC_CAN,            \
        .TxEventFifoControl = FDCAN_NO_TX_EVENTS, \
        .MessageMarker = 0,                       \
    }
#endif
#ifdef FDCAN3_DEV
#define FDCAN3_FILTER_CONFIG                     \
    {                                            \
        .IdType = FDCAN_STANDARD_ID,             \
        .FilterIndex = 0,                        \
        .FilterType = FDCAN_FILTER_MASK,         \
        .FilterConfig = FDCAN_FILTER_TO_RXFIFO0, \
        .FilterID1 = 0x00,                       \
        .FilterID2 = 0x00,                       \
    }
#define FDCAN3_TX_CONFIG                          \
    {                                             \
        .Identifier = FDCAN_DEFAULT_CONFIG,       \
        .IdType = FDCAN_STANDARD_ID,              \
        .TxFrameType = FDCAN_DATA_FRAME,          \
        .DataLength = FDCAN_DEFAULT_CONFIG,       \
        .ErrorStateIndicator = FDCAN_ESI_ACTIVE,  \
        .BitRateSwitch = FDCAN_BRS_OFF,           \
        .FDFormat = FDCAN_CLASSIC_CAN,            \
        .TxEventFifoControl = FDCAN_NO_TX_EVENTS, \
        .MessageMarker = 0,                       \
    }
#endif

void bsp_fdcan_filterinit(uint8_t dev_id);
void bsp_fdcan_send(uint8_t dev_id, uint32_t id, uint8_t *data, uint8_t len);
#endif