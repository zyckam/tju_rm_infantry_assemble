#include "ospi_log_task.h"
#include "main_task.h"
#include "string.h"
extern const char *BUILD_TIME;

para_t log_para = {0};
catalog_t catalog = {0};
extern log_user_info_t log_user;
void ospi_log_task(void const *argument)
{

    vTaskDelay(10);
    bsp_log_init();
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
    while (log_para.log_total_index >= 900)
    {
        vTaskDelay(1000);
    }
    acv.test_flag.log_init_down = 1;
    LOG_INFO("log_task finish init\n");
    LOG_INFO("log_task finish init\n");
    LOG_INFO("log_task finish init\n");

    while (1)
    {
        if (catalog.syslog_write_point < log_para.write_point - 200)
        {
            // LOG_INFO("this is a test information!\n");
            // vTaskDelay(20);
        }
        else if (catalog.syslog_write_point < log_para.write_point - 100)
        {
            LOG_INFO("LOG IS FULL!\n");
        }

        if (log_user.user_update == LOG_READ)
        {

            bsp_output_log(FLASH_SYSLOG_ZONE, log_user.read_id);
            log_user.user_update = 0;
            count_ = 0;
        }
        if (log_user.user_update == LOG_CLEAR)
        {
            acv.test_flag.log_stop = 1;
            bsp_clear_total_log();
            log_user.user_update = 0;
        }

        count_++;
        vTaskDelay(1);
    }
}