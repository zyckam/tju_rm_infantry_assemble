#include "referee_task.h"
#include "CRC8_CRC16.h"
#include "fifo.h"
#include "protocol.h"
#include "main.h"
#include "usart.h"
#include "referee.h"
#include "stm32h723xx.h"
#include "cmsis_os.h"
#include "bsp_dwt.h"
static void referee_unpack_fifo_data(void);
void referee_init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num);
extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart1_tx;
/*dma buffer*/
__attribute__((section(".dma_buffer"), aligned(4)))
uint8_t referee_buf[2][USART_RX_BUF_LENGHT];
/*fifo buffer*/
fifo_s_t referee_fifo;
uint8_t referee_fifo_buf[REFEREE_FIFO_BUF_LENGTH];
unpack_data_t referee_unpack_obj;

uint32_t dwt_count_referee;
float dwt_period_referee;

static uint32_t dwt_code_referee_count = 0;
fp32 dwt_code_referee = 0;
extern QueueHandle_t print_queue;
extern QueueHandle_t log_queue;
void referee_usart_task(void const *argument)
{
    ADD_PRINT("into referee_usart_task~\n");
    init_referee_struct_data();
    fifo_s_init(&referee_fifo, referee_fifo_buf, REFEREE_FIFO_BUF_LENGTH);

    ADD_LOG("referee task finish init\n");
    while (1)
    {
        DWT_GetDeltaT(&dwt_code_referee_count);
        dwt_period_referee = DWT_GetDeltaT(&dwt_count_referee);
        // taskENTER_CRITICAL();
        referee_unpack_fifo_data();
        // taskEXIT_CRITICAL();
        dwt_code_referee = DWT_GetDeltaT(&dwt_code_referee_count);
        vTaskDelay(10);
    }
}

void referee_unpack_fifo_data(void)
{
    uint8_t byte = 0;
    uint8_t sof = HEADER_SOF;
    unpack_data_t *p_obj = &referee_unpack_obj;

    while (fifo_s_used(&referee_fifo))
    {
        byte = fifo_s_get(&referee_fifo);
        switch (p_obj->unpack_step)
        {
        case STEP_HEADER_SOF:
        {
            if (byte == sof)
            {
                p_obj->unpack_step = STEP_LENGTH_LOW;
                p_obj->protocol_packet[p_obj->index++] = byte;
            }
            else
            {
                p_obj->index = 0;
            }
        }
        break;

        case STEP_LENGTH_LOW:
        {
            p_obj->data_len = byte;
            p_obj->protocol_packet[p_obj->index++] = byte;
            p_obj->unpack_step = STEP_LENGTH_HIGH;
        }
        break;

        case STEP_LENGTH_HIGH:
        {
            p_obj->data_len |= (byte << 8);
            p_obj->protocol_packet[p_obj->index++] = byte;

            if (p_obj->data_len < (REF_PROTOCOL_FRAME_MAX_SIZE - REF_HEADER_CRC_CMDID_LEN))
            {
                p_obj->unpack_step = STEP_FRAME_SEQ;
            }
            else
            {
                p_obj->unpack_step = STEP_HEADER_SOF;
                p_obj->index = 0;
            }
        }
        break;
        case STEP_FRAME_SEQ:
        {
            p_obj->protocol_packet[p_obj->index++] = byte;
            p_obj->unpack_step = STEP_HEADER_CRC8;
        }
        break;

        case STEP_HEADER_CRC8:
        {
            p_obj->protocol_packet[p_obj->index++] = byte;

            if (p_obj->index == REF_PROTOCOL_HEADER_SIZE)
            {
                if (verify_CRC8_check_sum(p_obj->protocol_packet, REF_PROTOCOL_HEADER_SIZE))
                {
                    p_obj->unpack_step = STEP_DATA_CRC16;
                }
                else
                {
                    p_obj->unpack_step = STEP_HEADER_SOF;
                    p_obj->index = 0;
                }
            }
        }
        break;

        case STEP_DATA_CRC16:
        {
            if (p_obj->index < (REF_HEADER_CRC_CMDID_LEN + p_obj->data_len))
            {
                p_obj->protocol_packet[p_obj->index++] = byte;
            }
            if (p_obj->index >= (REF_HEADER_CRC_CMDID_LEN + p_obj->data_len))
            {
                p_obj->unpack_step = STEP_HEADER_SOF;
                p_obj->index = 0;

                if (verify_CRC16_check_sum(p_obj->protocol_packet, REF_HEADER_CRC_CMDID_LEN + p_obj->data_len))
                {
                    referee_data_solve(p_obj->protocol_packet);
                }
            }
        }
        break;

        default:
        {
            p_obj->unpack_step = STEP_HEADER_SOF;
            p_obj->index = 0;
        }
        break;
        }
    }
}

void USART1_IRQHandler(void)
{
    // if (huart1.Instance->ISR & UART_FLAG_RXNE)
    // {
    //     __HAL_UART_CLEAR_PEFLAG(&huart1);
    // }
    // // 处理过载错误
    // if (USART1->ISR & USART_ISR_ORE)
    // {
    //     uint8_t data = USART1->RDR;
    //     __HAL_UART_CLEAR_OREFLAG(&huart1); // 清除溢出错误标志
    //     __HAL_DMA_SET_COUNTER(&hdma_usart1_rx, USART_RX_BUF_LENGHT);
    //     ((DMA_Stream_TypeDef *)hdma_usart1_rx.Instance)->CR |= DMA_SxCR_CT;
    //     __HAL_DMA_ENABLE(&hdma_usart1_rx);
    // }
    if (USART1->ISR & UART_FLAG_IDLE)
    {
        __HAL_UART_CLEAR_IDLEFLAG(&huart1);
        static uint16_t this_time_rx_len = 0;

        __HAL_DMA_DISABLE(&hdma_usart1_rx);
        this_time_rx_len = USART_RX_BUF_LENGHT - __HAL_DMA_GET_COUNTER(&hdma_usart1_rx);
        fifo_s_puts(&referee_fifo, (char *)referee_buf[0], this_time_rx_len);

        __HAL_DMA_ENABLE(&hdma_usart1_rx);
        // static uint16_t this_time_rx_len = 0;
        // if ((((DMA_Stream_TypeDef *)hdma_usart1_rx.Instance)->CR & DMA_SxCR_CT) == RESET)
        // {
        //     __HAL_DMA_DISABLE(&hdma_usart1_rx);
        //     this_time_rx_len = USART_RX_BUF_LENGHT - __HAL_DMA_GET_COUNTER(&hdma_usart1_rx);
        //     __HAL_DMA_SET_COUNTER(&hdma_usart1_rx, USART_RX_BUF_LENGHT);
        //     ((DMA_Stream_TypeDef *)hdma_usart1_rx.Instance)->CR |= DMA_SxCR_CT;
        //     __HAL_DMA_ENABLE(&hdma_usart1_rx);
        //     fifo_s_puts(&referee_fifo, (char *)referee_buf[0], this_time_rx_len);
        // }
        // else
        // {
        //     __HAL_DMA_DISABLE(&hdma_usart1_rx);
        //     this_time_rx_len = USART_RX_BUF_LENGHT - __HAL_DMA_GET_COUNTER(&hdma_usart1_rx);
        //     __HAL_DMA_SET_COUNTER(&hdma_usart1_rx, USART_RX_BUF_LENGHT);
        //     ((DMA_Stream_TypeDef *)hdma_usart1_rx.Instance)->CR &= ~(DMA_SxCR_CT);
        //     __HAL_DMA_ENABLE(&hdma_usart1_rx);
        //     fifo_s_puts(&referee_fifo, (char *)referee_buf[1], this_time_rx_len);
        // }
    }
    ((DMA_Stream_TypeDef *)hdma_usart1_rx.Instance)->NDTR = sizeof(referee_buf[0]);
    memset(referee_buf[0], 0, sizeof(referee_buf[0]));
    HAL_UART_Receive_DMA(&huart1, (uint8_t *)referee_buf[0], sizeof(referee_buf[0]));
    HAL_UART_IRQHandler(&huart1);
}

void referee_init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num)
{
    HAL_UART_Receive_DMA(&huart1, (uint8_t *)rx1_buf, dma_buf_num);

    __HAL_UART_CLEAR_IDLEFLAG(&huart1);
    __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);
    // 使能DMA串口接收和发送
    // SET_BIT(huart1.Instance->CR3, USART_CR3_DMAR);
    // SET_BIT(huart1.Instance->CR3, USART_CR3_DMAT);
    // // 使能空闲中断
    // __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);
    __HAL_UART_CLEAR_IDLEFLAG(&huart1);
    // // 失效DMA
    // __HAL_DMA_DISABLE(&hdma_usart1_rx);
    // while (((DMA_Stream_TypeDef *)hdma_usart1_rx.Instance)->CR & DMA_SxCR_EN)
    //     __HAL_DMA_DISABLE(&hdma_usart1_rx);
    // __HAL_DMA_CLEAR_FLAG(&hdma_usart1_rx, DMA_LISR_TCIF1);
    // ((DMA_Stream_TypeDef *)hdma_usart1_rx.Instance)->PAR = (uint32_t)&(USART6->RDR);
    // // 内存缓冲区1
    // ((DMA_Stream_TypeDef *)hdma_usart1_rx.Instance)->M0AR = (uint32_t)(rx1_buf);
    // // 内存缓冲区2
    // ((DMA_Stream_TypeDef *)hdma_usart1_rx.Instance)->M1AR = (uint32_t)(rx2_buf);
    // // 数据长度
    // __HAL_DMA_SET_COUNTER(&hdma_usart1_rx, dma_buf_num);
    // // 使能双缓冲区
    // SET_BIT(((DMA_Stream_TypeDef *)hdma_usart1_rx.Instance)->CR, DMA_SxCR_DBM);
    // // 使能DMA
    // __HAL_DMA_ENABLE(&hdma_usart1_rx);
    // // 失效DMA
    // __HAL_DMA_DISABLE(&hdma_usart1_tx);
    // while (((DMA_Stream_TypeDef *)hdma_usart1_tx.Instance)->CR & DMA_SxCR_EN)
    //     __HAL_DMA_DISABLE(&hdma_usart1_tx);
    // ((DMA_Stream_TypeDef *)hdma_usart1_tx.Instance)->PAR = (uint32_t)&(USART6->RDR);
    // __HAL_UART_CLEAR_IDLEFLAG(&huart1);
}
