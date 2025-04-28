#include "ospi_log_task.h"
#include "main_task.h"
#include "string.h"
#include "bsp_dwt.h"
#include "task.h"
#include "user_lib.h"
extern const char *BUILD_TIME;

para_t log_para = {0};
catalog_t catalog = {0};
extern log_user_info_t log_user;

uint32_t dwt_count_log;
float dwt_period_log;

extern float dwt_period_main;
extern float dwt_period_fdcan;
extern float dwt_period_ins;
extern float dwt_period_referee;
extern float dwt_period_calculate;
extern float dwt_period_hmi;

extern osThreadId calculateTaskHandle;
extern osThreadId mainTaskHandle;
extern osThreadId insTaskHandle;
extern osThreadId fdcanTaskHandle;
extern osThreadId refereeTaskHandle;
extern osThreadId hmiTaskHandle;
extern osThreadId spilogTaskHandle;
void print_with_num(uint8_t *str, float period);
void ospi_log_task(void const *argument)
{
    PRINT("into ospi_log_task~\n");
    vTaskDelay(10);

    // bsp_clear_total_log();
    bsp_get_log_para(&log_para);
    log_para.log_total_index++;
    log_para.write_point += SYSLOG_SIZE;
    /*记录下一次上电的数据*/
    bsp_set_log_para(&log_para);
    catalog.syslog_size = 100;
    catalog.syslog_total_index = log_para.log_total_index - 1;
    catalog.syslog_write_point = log_para.write_point - SYSLOG_SIZE;
    memcpy(catalog.compile_time, BUILD_TIME, sizeof(catalog.compile_time));
    bsp_set_catalog(&catalog);
    bsp_get_catalog(&catalog);
    uint32_t count_ = 0;
    while (log_para.log_total_index >= MAX_CATALOG)
    {
        PRINT("\n------OSPI FLASH IS FULL!!!!!!-----\n");
        vTaskDelay(1000);
    }
    acv.test_flag.log_init_down = 1;
    LOG_INFO("log_task finish init\n");
    LOG_INFO("log_task finish init\n");
    LOG_INFO("log_task finish init\n");

    while (1)
    {
        dwt_period_log = DWT_GetDeltaT(&dwt_count_log);

        if (catalog.syslog_write_point < log_para.write_point - 200)
        {
            // LOG_INFO("this is a test information!\n");
            // vTaskDelay(20);
        }
        else if (catalog.syslog_write_point < log_para.write_point - 100)
        {
            LOG_INFO("LOG IS FULL!\n");
        }
        VAL_LIMIT(log_user.read_id, 0, MAX_CATALOG);
        if (log_user.user_update != 0)
        {
            switch (log_user.user_update)
            {

            case LOG_READ:
                print_with_num("\n/*************THIS LOG INDEX IS ", log_user.read_id);
                bsp_output_log(FLASH_SYSLOG_ZONE, log_user.read_id);
                break;
            case LOG_READ_THIS:
                uint16_t temp_num = catalog.syslog_total_index - log_user.read_id;
                if (catalog.syslog_total_index - log_user.read_id < 0)
                    temp_num = 0;
                VAL_LIMIT(temp_num, 0, MAX_CATALOG);
                print_with_num("\n/*************THIS LOG INDEX IS ", temp_num);
                bsp_output_log(FLASH_SYSLOG_ZONE, temp_num);
                break;

            case CATALOG_READ:
                PRINT("\n/**************CATALOG OF TOTAL LOGS**************/\n");
                bsp_output_log(FLASH_CATALOG_ZONE, catalog.syslog_total_index);
                break;
            case LOG_CLEAR:
                PRINT("/**************BEGIN OSPI FLASH CLEAR**************/\n");
                bsp_clear_total_log();
                PRINT("/**************OSPI FLASH CLEAR FINISH************/\n");
                break;
            case DEBUG_TASK:
                PRINT("/****************RTOS TASK INFORMATION***************/\n");

                print_with_num("FDCAN task min stack is ", uxTaskGetStackHighWaterMark(fdcanTaskHandle));
                print_with_num("FDCAN task period is ", dwt_period_fdcan);
                PRINT("----------------\n");
                print_with_num("MAIN task min stack is ", uxTaskGetStackHighWaterMark(mainTaskHandle));
                print_with_num("MAIN task period is ", dwt_period_main);
                PRINT("----------------\n");
                print_with_num("INS task min stack is ", uxTaskGetStackHighWaterMark(insTaskHandle));
                print_with_num("INS task period is ", dwt_period_ins);
                PRINT("----------------\n");
                print_with_num("REFEREE task min stack is ", uxTaskGetStackHighWaterMark(refereeTaskHandle));
                print_with_num("REFEREE task period is ", dwt_period_referee);
                PRINT("----------------\n");
                print_with_num("CALCULATE task min stack is ", uxTaskGetStackHighWaterMark(calculateTaskHandle));
                print_with_num("CALCULATE task period is ", dwt_period_calculate);
                PRINT("----------------\n");
                print_with_num("HMI task min stack is ", uxTaskGetStackHighWaterMark(hmiTaskHandle));
                print_with_num("HMI task period is ", dwt_period_hmi);
                PRINT("----------------\n");
                print_with_num("LOG task min stack is ", uxTaskGetStackHighWaterMark(spilogTaskHandle));
                print_with_num("LOG task period is ", dwt_period_log);
                break;
            case DEBUG_START:
                acv.test_flag.log_stop = 0;
                PRINT("\n------DEBUG START-----\n");
                break;
            case DEBUG_STOP:
                PRINT("\n------DEBUG STOP-----\n");
                acv.test_flag.log_stop = 1;
                break;
            }
            log_user.user_update = 0;
        }

        // if (count_ > 1000)
        // {
        //     count_ = 0;
        // }
        // count_++;
        vTaskDelay(1);
    }
}

void print_with_num(uint8_t *str, float period)
{
    char temp_num_str1[15] = {0};
    char temp_num_str2[15] = {0};
    char temp_print1_str[50] = {0};

    uint16_t task_period_ms = period * 10000;
    uint8_t task_period_s = floor(period);

    itoa((int)task_period_s, temp_num_str1, 10);
    itoa(task_period_ms, temp_num_str2, 10);

    memcpy(temp_print1_str, str, strlen(str));
    strcat(temp_print1_str, temp_num_str1);
    strcat(temp_print1_str, ".");

    if (task_period_ms < 10.0f)
        strcat(temp_print1_str, "000");
    else if (task_period_ms < 100.0f)
        strcat(temp_print1_str, "00");
    else if (task_period_ms < 1000.0f)
        strcat(temp_print1_str, "0");
    strcat(temp_print1_str, temp_num_str2);
    strcat(temp_print1_str, "\n");
    PRINT(temp_print1_str);
}