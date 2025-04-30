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

fp32 dwt_code_log = 0;
static uint32_t dwt_code_log_count = 0;

extern float dwt_period_main;
extern float dwt_period_fdcan;
extern float dwt_period_ins;
extern float dwt_period_referee;
extern float dwt_period_calculate;
extern float dwt_period_hmi;

extern float dwt_code_ins;
extern float dwt_code_main;
extern fp32 dwt_code_calculate;
extern fp32 dwt_code_fdcan;
extern fp32 dwt_code_referee;
extern fp32 dwt_code_hmi;
extern float cpu_usage;
uint16_t cpu_usage_count = 0;
void print_with_num(uint8_t *str, float period, uint8_t flag);
uint8_t InfoBuffer[500];
void ospi_log_task(void const *argument)
{
    PRINT("into ospi_log_task~\n", 1);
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
        PRINT("\n------OSPI FLASH IS FULL!!!!!!-----\n", 1);
        vTaskDelay(1000);
    }
    acv.test_flag.log_init_down = 1;
    LOG_INFO("log_task finish init\n");
    LOG_INFO("log_task finish init\n");
    LOG_INFO("log_task finish init\n");

    while (1)
    {
        DWT_GetDeltaT(&dwt_code_log_count);
        dwt_period_log = DWT_GetDeltaT(&dwt_count_log);
        if (count_ > 100)
        {
            if (cpu_usage_count > 0)
            {
                print_with_num("cpu usage:  ", cpu_usage, 1);
                cpu_usage_count++;
            }
            if (cpu_usage_count > 10)
                cpu_usage_count = 0;
            count_ = 0;
        }
        count_++;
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
                print_with_num("\n/*************THIS LOG INDEX IS ", log_user.read_id, 1);
                bsp_output_log(FLASH_SYSLOG_ZONE, log_user.read_id);
                break;
            case LOG_READ_THIS:
                uint16_t temp_num = catalog.syslog_total_index - log_user.read_id;
                if (catalog.syslog_total_index - log_user.read_id < 0)
                    temp_num = 0;
                VAL_LIMIT(temp_num, 0, MAX_CATALOG);
                print_with_num("\n/*************THIS LOG INDEX IS ", temp_num, 1);
                bsp_output_log(FLASH_SYSLOG_ZONE, temp_num);
                break;

            case CATALOG_READ:
                PRINT("\n/**************CATALOG OF TOTAL LOGS**************/\n", 1);
                bsp_output_log(FLASH_CATALOG_ZONE, catalog.syslog_total_index);
                break;
            case LOG_CLEAR:
                PRINT("/**************BEGIN OSPI FLASH CLEAR**************/\n", 1);
                bsp_clear_total_log();
                PRINT("/**************OSPI FLASH CLEAR FINISH************/\n", 1);
                break;
            case DEBUG_TASK:

                if (dwt_period_main == 0)
                    dwt_period_main = 0.000001f;
                if (dwt_period_fdcan == 0)
                    dwt_period_fdcan = 0.000001f;
                if (dwt_period_ins == 0)
                    dwt_period_ins = 0.000001f;
                if (dwt_period_referee == 0)
                    dwt_period_referee = 0.000001f;
                if (dwt_period_calculate == 0)
                    dwt_period_calculate = 0.000001f;
                if (dwt_period_hmi == 0)
                    dwt_period_hmi = 0.000001f;
                PRINT("/****************RTOS TASK INFORMATION***************/\n", 0);
                vTaskList((char *)InfoBuffer);
                PRINT("任务名        任务状态 优先级  剩余栈  任务号 \r\n", 0);
                PRINT(InfoBuffer, 0);
                PRINT("B:阻塞  R:就绪  D:删除  S:暂停  X:运行 \r\n", 0);
                PRINT("/****************RTOS TASK RUNTIM********************/\n", 0);
                print_with_num("fdcan_task\ntask period:", dwt_period_fdcan, 1);
                print_with_num("code period:", dwt_code_fdcan, 0);
                print_with_num("task usage:", dwt_code_fdcan / dwt_period_fdcan * 100, 0);

                print_with_num("main_task\ntask period:", dwt_period_main, 1);
                print_with_num("code period:", dwt_code_main, 0);
                print_with_num("task usage:", dwt_code_main / dwt_period_main * 100, 0);

                print_with_num("ins_task\ntask period:", dwt_period_ins, 1);
                print_with_num("code period:", dwt_code_ins, 0);
                print_with_num("task usage:", dwt_code_ins / dwt_period_ins * 100, 0);

                print_with_num("referee_usart_task\ntask period:", dwt_period_referee, 1);
                print_with_num("code period:", dwt_code_referee, 0);
                print_with_num("task usage:", dwt_code_referee / dwt_period_referee * 100, 0);

                print_with_num("calculate_task\ntask period:", dwt_period_calculate, 1);
                print_with_num("code period:", dwt_code_calculate, 0);
                print_with_num("task usage:", dwt_code_calculate / dwt_period_calculate * 100, 0);

                print_with_num("hmi_task\ntask period:", dwt_period_hmi, 1);
                print_with_num("code period:", dwt_code_hmi, 0);
                print_with_num("task usage:", dwt_code_hmi / dwt_period_hmi * 100, 0);

                print_with_num("ospi_log_task\ntask period:", dwt_period_log, 1);
                print_with_num("code period:", dwt_code_log, 0);
                print_with_num("task usage:", dwt_code_log / dwt_period_log * 100, 0);
                PRINT("/*******************CPU USAGE******************/\n", 0);
                print_with_num("cpu usage:  ", cpu_usage, 1);
                cpu_usage_count = 1;
                break;
            case DEBUG_START:
                acv.test_flag.log_stop = 0;
                PRINT("\n------DEBUG START-----\n", 1);
                break;
            case DEBUG_STOP:
                PRINT("\n------DEBUG STOP-----\n", 1);
                acv.test_flag.log_stop = 1;
                break;
            }
            log_user.user_update = 0;
        }
        dwt_code_log = DWT_GetDeltaT(&dwt_code_log_count);
        vTaskDelay(1);
    }
}

void print_with_num(uint8_t *str, float period, uint8_t flag)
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
    PRINT(temp_print1_str, flag);
}