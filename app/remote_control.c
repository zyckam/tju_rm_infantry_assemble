#include "remote_control.h"
#include "string.h"
#include "main.h"
#include "stm32h723xx.h"
#include "usart.h"
#include "main_task.h"
#include "buzzer_detect.h"
#define RC_CHANNAL_ERROR_VALUE 700

extern UART_HandleTypeDef huart5;
extern DMA_HandleTypeDef hdma_uart5_rx;

static int16_t RC_abs(int16_t value);
static void sbus_to_rc(volatile const uint8_t *sbus_buf, RC_ctrl_t *rc_ctrl);

RC_ctrl_t rc_ctrl;

__attribute__((section(".dma_buffer"), aligned(4)))
uint8_t sbus_rx_buf[2][SBUS_RX_BUF_NUM];

void remote_control_init(void)
{
    RC_Init(sbus_rx_buf[0], sbus_rx_buf[1], SBUS_RX_BUF_NUM);
}

const RC_ctrl_t *get_remote_control_point(void)
{
    return &rc_ctrl;
}

uint8_t RC_data_is_error(void)
{
    if (RC_abs(rc_ctrl.rc.ch[0]) > RC_CHANNAL_ERROR_VALUE)
    {
        goto error;
    }
    if (RC_abs(rc_ctrl.rc.ch[1]) > RC_CHANNAL_ERROR_VALUE)
    {
        goto error;
    }
    if (RC_abs(rc_ctrl.rc.ch[2]) > RC_CHANNAL_ERROR_VALUE)
    {
        goto error;
    }
    if (RC_abs(rc_ctrl.rc.ch[3]) > RC_CHANNAL_ERROR_VALUE)
    {
        goto error;
    }
    if (rc_ctrl.rc.s[0] == 0)
    {
        goto error;
    }
    if (rc_ctrl.rc.s[1] == 0)
    {
        goto error;
    }
    return 0;

error:
    rc_ctrl.rc.ch[0] = 0;
    rc_ctrl.rc.ch[1] = 0;
    rc_ctrl.rc.ch[2] = 0;
    rc_ctrl.rc.ch[3] = 0;
    rc_ctrl.rc.ch[4] = 0;
    rc_ctrl.rc.s[0] = RC_SW_DOWN;
    rc_ctrl.rc.s[1] = RC_SW_DOWN;
    rc_ctrl.mouse.x = 0;
    rc_ctrl.mouse.y = 0;
    rc_ctrl.mouse.z = 0;
    rc_ctrl.mouse.press_l = 0;
    rc_ctrl.mouse.press_r = 0;
    rc_ctrl.key.v = 0;
    return 1;
}

void slove_RC_lost(void)
{
    RC_restart(SBUS_RX_BUF_NUM);
}

void slove_data_error(void)
{
    RC_restart(SBUS_RX_BUF_NUM);
}

void UART5_IRQHandler(void)
{
    if (huart5.Instance->ISR & UART_FLAG_RXNE)
    {
        __HAL_UART_CLEAR_PEFLAG(&huart5);
    }
    if (UART5->ISR & UART_FLAG_IDLE)
    {
        uint16_t this_time_rx_len = 0;

        __HAL_UART_CLEAR_IDLEFLAG(&huart5);

        if ((((DMA_Stream_TypeDef *)(hdma_uart5_rx.Instance))->CR & DMA_SxCR_CT) == RESET)
        {
            __HAL_DMA_DISABLE(&hdma_uart5_rx);
            this_time_rx_len = SBUS_RX_BUF_NUM - ((DMA_Stream_TypeDef *)(hdma_uart5_rx.Instance))->NDTR;
            ((DMA_Stream_TypeDef *)(hdma_uart5_rx.Instance))->NDTR = SBUS_RX_BUF_NUM;
            ((DMA_Stream_TypeDef *)(hdma_uart5_rx.Instance))->CR |= DMA_SxCR_CT;
            __HAL_DMA_ENABLE(&hdma_uart5_rx);

            if (this_time_rx_len == RC_FRAME_LENGTH)
            {
                acv.init_state.device_online.rc_online = 1;
                sbus_to_rc(sbus_rx_buf[0], &rc_ctrl);
                // detect_hook(DBUS_TOE);
            }
        }
        else
        {
            __HAL_DMA_DISABLE(&hdma_uart5_rx);
            this_time_rx_len = SBUS_RX_BUF_NUM - ((DMA_Stream_TypeDef *)hdma_uart5_rx.Instance)->NDTR;
            ((DMA_Stream_TypeDef *)hdma_uart5_rx.Instance)->NDTR = SBUS_RX_BUF_NUM;
            ((DMA_Stream_TypeDef *)(hdma_uart5_rx.Instance))->CR &= ~(DMA_SxCR_CT);
            __HAL_DMA_ENABLE(&hdma_uart5_rx);

            if (this_time_rx_len == RC_FRAME_LENGTH)
            {
                acv.init_state.device_online.rc_online = 1;
                sbus_to_rc(sbus_rx_buf[1], &rc_ctrl);
                // detect_hook(DBUS_TOE);
            }
        }
    }
    __HAL_UART_CLEAR_PEFLAG(&huart5);
    // HAL_UART_IRQHandler(&huart5);
}

static int16_t RC_abs(int16_t value)
{
    if (value > 0)
    {
        return value;
    }
    else
    {
        return -value;
    }
}

static void sbus_to_rc(volatile const uint8_t *sbus_buf, RC_ctrl_t *rc_ctrl)
{
    if (sbus_buf == NULL || rc_ctrl == NULL)
    {
        return;
    }
    BUZZER_DETECT(RC_LOSE);
    rc_ctrl->rc.ch[0] = (sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07ff;
    rc_ctrl->rc.ch[1] = ((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07ff;
    rc_ctrl->rc.ch[2] = ((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) | (sbus_buf[4] << 10)) & 0x07ff;
    rc_ctrl->rc.ch[3] = ((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07ff;
    rc_ctrl->rc.s[0] = ((sbus_buf[5] >> 4) & 0x000C) >> 2;
    rc_ctrl->rc.s[1] = ((sbus_buf[5] >> 4) & 0x0003);
    rc_ctrl->mouse.x = sbus_buf[6] | (sbus_buf[7] << 8);
    rc_ctrl->mouse.y = sbus_buf[8] | (sbus_buf[9] << 8);
    rc_ctrl->mouse.z = sbus_buf[10] | (sbus_buf[11] << 8);
    rc_ctrl->mouse.press_l = sbus_buf[12];
    rc_ctrl->mouse.press_r = sbus_buf[13];
    rc_ctrl->key.v = sbus_buf[14] | (sbus_buf[15] << 8);
    rc_ctrl->rc.ch[4] = sbus_buf[16] | (sbus_buf[17] << 8);

    rc_ctrl->rc.ch[0] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[1] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[2] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[4] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[3] -= RC_CH_VALUE_OFFSET;
}
