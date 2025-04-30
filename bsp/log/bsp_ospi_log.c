#include "bsp_ospi_log.h"
#include "w25q64.h"
#include "usart.h"
#include "main_task.h"
#include "bsp_dwt.h"
#include "freertos.h"
/*
地址划分
总8192000bytes  hex: 7D0000

*/
extern UART_HandleTypeDef huart7;
extern DMA_HandleTypeDef hdma_uart7_rx;
extern float log_run_time;
__attribute__((section(".dma_buffer"), aligned(4)))
uint8_t log_tx_buffer[64] = {0};
__attribute__((section(".dma_buffer"), aligned(4)))
uint8_t log_rx_buffer[8] = {0};
log_user_info_t log_user;
static const flash_table_t flash_table[3] = {
    // 0.
    {.zone = FLASH_PARA_ZONE, .start_address = 0x0000000, .end_address = 0x0FFF}, // 4Kbytes
    // 1. 目录+参数区：根据编译日期和上电序号进行归类，记录每次日志的存储地址、日志索引、日志大小，通过目录可以获取整个日志文件的概况；
    // 假设一次上电平均记录50字节数据，可记录901次，一天上电100次，可用9天
    {.zone = FLASH_CATALOG_ZONE, .start_address = 0x0001000, .end_address = 0xAFFF}, // 44k
    // 2. 日志区：这是我们主要的存储区，记录系统的日志，不支持环写，日志存满发出提示。
    // 假设一次上电平均记录8.83k字节数据，可记录900次左右，一天上电100次，可用9天
    {.zone = FLASH_SYSLOG_ZONE, .start_address = 0xB000, .end_address = 0x07CFFFF}, // 8000k-48k
};
void bsp_log_init(void)
{
    HAL_UART_Receive_DMA(&huart7, (uint8_t *)log_rx_buffer, sizeof(log_rx_buffer));
    __HAL_UART_CLEAR_IDLEFLAG(&huart7);
    __HAL_UART_ENABLE_IT(&huart7, UART_IT_IDLE);
    DWT_Delay(0.01f);
}
void bsp_get_log_para(para_t *para_get)
{
    OSPI_W25Qxx_ReadBuffer((uint8_t *)para_get, 0x00, sizeof(para_t));
}

void bsp_set_log_para(para_t *para_set)
{

    /*1. clear*/
    OSPI_W25Qxx_SectorErase(0X00);
    /*2. write para_t at first 16 bytes*/
    OSPI_W25Qxx_WriteBuffer((uint8_t *)para_set, 0x00, sizeof(para_t));
}

void bsp_set_catalog(catalog_t *catalog_set)
{

    /*1. clear only once*/

    /*2. write para_t at first 16 bytes*/
    OSPI_W25Qxx_WriteBuffer((uint8_t *)catalog_set,
                            flash_table[1].start_address + (catalog_set->syslog_total_index) * CATALOG_SIZE,
                            sizeof(catalog_t));
}

void bsp_get_catalog(catalog_t *catalog_get)
{
    catalog_t temp_catalog = {0};
    memcpy(&temp_catalog, catalog_get, sizeof(catalog_t));
    OSPI_W25Qxx_ReadBuffer((uint8_t *)catalog_get,
                           flash_table[1].start_address + (temp_catalog.syslog_total_index) * CATALOG_SIZE,
                           sizeof(catalog_t));
}
extern para_t log_para;
void bsp_set_syslog(uint8_t *data, catalog_t *catalog_get, uint16_t size)
{

    if ((catalog.syslog_write_point > log_para.write_point - 60) || acv.test_flag.log_stop == 1)
    {
        return;
    }
    if (acv.test_flag.log_init_down == 1)
    {
        char temp_head[15] = {0};
        char temp_time[10] = {0};
        strcat(temp_head, "[LOG][");
        itoa((int)log_run_time, temp_time, 10);
        strcat(temp_head, temp_time);
        strcat(temp_head, ".");
        int temp_num = (float)((float)log_run_time - floor(log_run_time)) * 1000;
        itoa(temp_num, temp_time, 10);
        strcat(temp_head, temp_time);
        strcat(temp_head, "]: ");
        OSPI_W25Qxx_WriteBuffer(temp_head, (uint32_t)catalog_get->syslog_write_point, strlen(temp_head));
        catalog_get->syslog_write_point += strlen(temp_head);

        OSPI_W25Qxx_WriteBuffer(data, (uint32_t)catalog_get->syslog_write_point, size);
        catalog_get->syslog_write_point += size;
    }
}
void bsp_output_log(uint8_t log_type, uint16_t syslog_index)
{
    memset(log_tx_buffer, 0, sizeof(log_tx_buffer));
    uint8_t temp_tx_size = 0;
    catalog_t temp_catalog = {0};
    switch (log_type)
    {

    case FLASH_PARA_ZONE:

        break;
    case FLASH_CATALOG_ZONE:

        uint16_t output_index_count = 0;
        while (output_index_count <= syslog_index)
        {

            OSPI_W25Qxx_ReadBuffer(&temp_catalog, flash_table[1].start_address + output_index_count * CATALOG_SIZE, sizeof(catalog_t));
            /*index*/
            bsp_send_no_log("log index: ", strlen("log index: "), 1);
            temp_tx_size = 5;
            char str_index_num[5] = {0};
            itoa(temp_catalog.syslog_total_index, str_index_num, 10);
            memcpy(log_tx_buffer, str_index_num, temp_tx_size);
            log_tx_buffer[temp_tx_size] = '\n';
            HAL_UART_Transmit_DMA(&huart7, log_tx_buffer, temp_tx_size + 1);
            DWT_Delay(0.01f);
            memset(log_tx_buffer, 0, sizeof(log_tx_buffer));
            /*compile time*/
            bsp_send_no_log("compile time: ", strlen("compile time: "), 1);
            temp_tx_size = 32;
            memcpy(log_tx_buffer, &temp_catalog.compile_time, temp_tx_size);
            log_tx_buffer[temp_tx_size] = '\n';
            HAL_UART_Transmit_DMA(&huart7, log_tx_buffer, temp_tx_size + 1);
            DWT_Delay(0.01f);
            memset(log_tx_buffer, 0, sizeof(log_tx_buffer));
            memset(&temp_catalog, 0, sizeof(catalog_t));
            output_index_count++;
        }

        break;
    case FLASH_SYSLOG_ZONE:

        uint32_t output_byte_count = 0;

        memset(log_tx_buffer, 0, sizeof(log_tx_buffer));
        memcpy(log_tx_buffer, '\n', sizeof('\n'));
        HAL_UART_Transmit_DMA(&huart7, log_tx_buffer, 1);
        DWT_Delay(0.01f);

        OSPI_W25Qxx_ReadBuffer(&temp_catalog, flash_table[1].start_address + syslog_index * CATALOG_SIZE, sizeof(catalog_t));

        /*index*/
        temp_tx_size = 5;
        char str_index_num[5] = {0};
        itoa(temp_catalog.syslog_total_index, str_index_num, 10);
        memcpy(log_tx_buffer, str_index_num, temp_tx_size);
        log_tx_buffer[temp_tx_size] = '\n';
        HAL_UART_Transmit_DMA(&huart7, log_tx_buffer, temp_tx_size + 1);
        DWT_Delay(0.01f);
        memset(log_tx_buffer, 0, sizeof(log_tx_buffer));
        /*compile time*/
        temp_tx_size = 32;
        memcpy(log_tx_buffer, &temp_catalog.compile_time, temp_tx_size);
        log_tx_buffer[temp_tx_size] = '\n';
        HAL_UART_Transmit_DMA(&huart7, log_tx_buffer, temp_tx_size + 1);
        DWT_Delay(0.01f);
        memset(log_tx_buffer, 0, sizeof(log_tx_buffer));
        while (output_byte_count < SYSLOG_SIZE)
        {
            output_byte_count += sizeof(log_tx_buffer);
            OSPI_W25Qxx_ReadBuffer(log_tx_buffer, flash_table[2].start_address + syslog_index * SYSLOG_SIZE + output_byte_count, sizeof(log_tx_buffer));
            for (uint16_t i = 0; i < sizeof(log_tx_buffer); ++i)
            {
                if ((log_tx_buffer[i] == 0xff &&
                     log_tx_buffer[i + 1] == 0xff &&
                     log_tx_buffer[i + 2] == 0xff &&
                     log_tx_buffer[i + 3] == 0xff) &&
                    (i + 3 < sizeof(log_tx_buffer)))
                {
                    HAL_UART_Transmit_DMA(&huart7, log_tx_buffer, i);
                    DWT_Delay(0.01f);

                    memset(log_tx_buffer, 0, sizeof(log_tx_buffer));
                    memcpy(log_tx_buffer, '\n', sizeof('\n'));
                    HAL_UART_Transmit_DMA(&huart7, log_tx_buffer, 1);
                    DWT_Delay(0.01f);

                    return;
                }
            }

            HAL_UART_Transmit_DMA(&huart7, log_tx_buffer, sizeof(log_tx_buffer));
            DWT_Delay(0.01f);
            memset(log_tx_buffer, 0, sizeof(log_tx_buffer));
        }

        break;

    default:
        break;
    }
}
void bsp_clear_total_log()
{
    para_t para = {0};
    para.log_total_index = 0;
    acv.test_flag.log_stop = 1;
    para.write_point = flash_table[2].start_address;
    /*0. stop all log output*/

    /*1. clear*/
    for (uint16_t i = 0; i < 10; ++i)
        OSPI_W25Qxx_BlockErase_64K(i * 0x10000);

    /*2. write para_t at first 4k bytes*/
    bsp_set_log_para(&para);

    bsp_send_no_log("~~~~~~~~~~~ospi flash clear ok~~~~~~~~~", sizeof("~~~~~~~~~~~ospi flash clear ok~~~~~~~~~"), 1);
    // memset(log_tx_buffer, 0, sizeof(log_tx_buffer));
    // memcpy(log_tx_buffer, "~~~~~~~~~~~ospi flash clear ok~~~~~~~~~", sizeof("~~~~~~~~~~~ospi flash clear ok~~~~~~~~~"));
    // HAL_UART_Transmit_DMA(&huart7, log_tx_buffer, sizeof(log_tx_buffer));
    // DWT_Delay(0.01f);
}
extern SemaphoreHandle_t print_xSemaphore;
__attribute__((section(".dma_buffer"), aligned(4)))
uint8_t print_buffer[256] = {0};

/*flag: 1with debug  0withoutdebug*/
void bsp_send_no_log(uint8_t *data, uint16_t size, uint8_t flag)
{
    if (acv.test_flag.log_stop == 1)
        return;
#if defined(DEBUG_MODE)
    if (xSemaphoreTake(print_xSemaphore, portMAX_DELAY))
    {

        memset(print_buffer, 0, sizeof(print_buffer));
        if (flag == 1)
        {
            char temp_head[15] = {0};
            char temp_time[10] = {0};
            strcat(temp_head, "[DEBUG][");
            itoa((int)log_run_time, temp_time, 10);
            strcat(temp_head, temp_time);
            strcat(temp_head, ".");
            int temp_num = (float)((float)log_run_time - floor(log_run_time)) * 1000;
            itoa(temp_num, temp_time, 10);
            strcat(temp_head, temp_time);
            strcat(temp_head, "]: ");
            memcpy(print_buffer, temp_head, strlen(temp_head));
            memcpy(&print_buffer[strlen(temp_head)], data, size);
        }
        else
        {
            memcpy(print_buffer, data, size);
        }

        while (!__HAL_UART_GET_FLAG(&huart7, UART_FLAG_TC))
        {
        };
        HAL_UART_Transmit_DMA(&huart7, print_buffer, strlen(print_buffer));

        xSemaphoreGive(print_xSemaphore); // 释放互斥量
        DWT_Delay(0.003f);
    }
#endif
}

#define DEBUG_CASE(ID)             \
    case ID:                       \
        log_user.user_update = ID; \
        break;
void UART7_IRQHandler(void)
{
    if (huart7.Instance->ISR & UART_FLAG_RXNE)
    {
        __HAL_UART_CLEAR_PEFLAG(&huart7);
    }

    if (__HAL_UART_GET_FLAG(&huart7, UART_FLAG_IDLE))
    {
        __HAL_UART_CLEAR_IDLEFLAG(&huart7);
        HAL_UART_Receive_DMA(&huart7, (uint8_t *)log_rx_buffer, sizeof(log_rx_buffer));
        if (log_rx_buffer[0] == 0x67 && log_rx_buffer[1] == 0x67)
        {
            uint8_t data_len = log_rx_buffer[3];
            if (log_rx_buffer[data_len + 4] == 0xff && log_rx_buffer[data_len + 5] == 0xff)
            {
                switch (log_rx_buffer[2])
                {
                case LOG_READ:
                    log_user.user_update = LOG_READ;
                    log_user.read_id = ((uint16_t)log_rx_buffer[5] << 8) | log_rx_buffer[4];
                    break;
                case LOG_READ_THIS:
                    log_user.user_update = LOG_READ_THIS;
                    log_user.read_id = ((uint16_t)log_rx_buffer[5] << 8) | log_rx_buffer[4];
                    break;

                    DEBUG_CASE(CATALOG_READ)
                    DEBUG_CASE(LOG_CLEAR)
                    DEBUG_CASE(DEBUG_TASK)
                    DEBUG_CASE(DEBUG_STOP)
                    DEBUG_CASE(DEBUG_START)
                default:
                    break;
                }
            }
            else
            {

                // Handle error: invalid end bytes
            }
        }
        else
        {
        }
        ((DMA_Stream_TypeDef *)hdma_uart7_rx.Instance)->NDTR = sizeof(log_rx_buffer);
        memset(log_rx_buffer, 0, sizeof(log_rx_buffer));
    }
    HAL_UART_IRQHandler(&huart7);
}