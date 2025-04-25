#include "bsp_tjc_hmi.h"
#include "usart.h"
#include "bsp_dwt.h"
extern UART_HandleTypeDef huart10;
extern DMA_HandleTypeDef hdma_usart10_rx;

__attribute__((section(".dma_buffer"), aligned(4)))
uint8_t hmi_tx_buffer[128] = {0};
__attribute__((section(".dma_buffer"), aligned(4)))
uint8_t hmi_rx_buffer[128] = {0};

hmi_rx_data_t hmi_rx_data;
void bsp_tjc_hmi_init(void)
{
    HAL_UART_Receive_DMA(&huart10, (uint8_t *)hmi_rx_buffer, sizeof(hmi_rx_buffer));

    __HAL_UART_CLEAR_IDLEFLAG(&huart10);
    __HAL_UART_ENABLE_IT(&huart10, UART_IT_IDLE);
    DWT_Delay(0.001f);
}

void bsp_tjc_hmi_send_data(uint8_t *data, uint16_t len)
{
    if (len > 124)
        return;
    memset(hmi_tx_buffer, 0, sizeof(hmi_tx_buffer));
    memcpy(hmi_tx_buffer, data, len);
    hmi_tx_buffer[len] = 0xff;
    hmi_tx_buffer[len + 1] = 0xff;
    hmi_tx_buffer[len + 2] = 0xff;
    // hmi_tx_buffer[len + 3] = '\n';
    HAL_UART_Transmit_DMA(&huart10, hmi_tx_buffer, len + 3);
}

void USART10_IRQHandler(void)
{

    if (__HAL_UART_GET_FLAG(&huart10, UART_FLAG_IDLE))
    {
        HAL_UART_Receive_DMA(&huart10, (uint8_t *)hmi_rx_buffer, sizeof(hmi_rx_buffer));
        if (hmi_rx_buffer[0] == 0x76 && hmi_rx_buffer[1] == 0x76)
        {
            uint8_t data_len = hmi_rx_buffer[3];
            if (hmi_rx_buffer[data_len + 3] == 0xff && hmi_rx_buffer[data_len + 4] == 0xff && hmi_rx_buffer[data_len + 5] == 0xff)
            {
                switch (hmi_rx_buffer[2])
                {
                case HMI_OFFLINE_ID:
                    memcpy(&hmi_rx_data.hmi_rx_offline.data, &hmi_rx_buffer[3], data_len);
                    // Handle the offline data
                    break;
                default:
                    break;
                }
            }
            else
            {
                // Handle error: invalid end bytes
            }
        }

        __HAL_UART_CLEAR_IDLEFLAG(&huart10);
    }
    HAL_UART_IRQHandler(&huart10);
}