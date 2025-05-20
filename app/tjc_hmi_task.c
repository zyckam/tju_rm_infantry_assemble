#include "tjc_hmi_task.h"
#include "bsp_tjc_hmi.h"
#include "bsp_dwt.h"

#include "cmsis_os.h"
#include "string.h"

#include "main_task.h"
#include "compile_time.h"

static void log_info(uint8_t *log_str, float run_time);
extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;

float run_time = 0;
float dwt_period_hmi = 0;
uint32_t dwt_count_hmi = 0;

static uint32_t dwt_code_hmi_count = 0;
fp32 dwt_code_hmi = 0;

char run_time_str[20] = {0};
char str_universe1[90] = {""};
extern QueueHandle_t print_queue;
extern QueueHandle_t log_queue;
void hmi_task(void const *argument)
{
    ADD_PRINT("into hmi_task~\n");
    vTaskDelay(200);
    bsp_tjc_hmi_init();
    strcat(str_universe1, "page1.t0.txt+=\"");
    strcat(str_universe1, BUILD_TIME);
    strcat(str_universe1, "------;\"");
    bsp_tjc_hmi_send_data((uint8_t *)str_universe1, strlen(str_universe1));
    vTaskDelay(20);
    memset(str_universe1, 0, sizeof(str_universe1));
    vTaskDelay(1000);

    ADD_LOG("hmi_task finish init\n");
    while (1)
    {
        DWT_GetDeltaT(&dwt_code_hmi_count);
        dwt_period_hmi = DWT_GetDeltaT(&dwt_count_hmi);
        run_time = DWT_GetTimeline_s();
        /****************PAGE1********************/

        /****************PAGE0********************/
        // 功率设置值
        char str_p_set[20] = {"x1.val="};
        char num1_str[10] = {0};
        itoa((int)(acv.hardware_set.power_limit * 100), num1_str, 10);
        strcat(str_p_set, num1_str);
        bsp_tjc_hmi_send_data((uint8_t *)str_p_set, strlen(str_p_set));
        vTaskDelay(10);

        // 功率实际值
        char str_p_pre[20] = {"x0.val="};
        char num2_str[10] = {0};
        itoa((int)(acv.sensor_state.power_cali * 100), num2_str, 10);
        strcat(str_p_pre, num2_str);
        bsp_tjc_hmi_send_data((uint8_t *)str_p_pre, strlen(str_p_pre));
        vTaskDelay(10);

        dwt_code_hmi = DWT_GetDeltaT(&dwt_code_hmi_count);
        vTaskDelay(10);
    }
}

static void log_info(uint8_t *log_str, float run_time)
{
    memset(str_universe1, 0, sizeof(str_universe1));
    strcat(str_universe1, "page1.g0.txt+=\"[");
    itoa(run_time, run_time_str, 10);
    strcat(str_universe1, run_time_str);
    strcat(str_universe1, "]: ");

    strcat(str_universe1, log_str);
    if (run_time < 9.9f)
        strcat(str_universe1, "----;\"");
    else if (run_time < 99.9f)
        strcat(str_universe1, "---;\"");
    else if (run_time < 999.9f)
        strcat(str_universe1, "--;\"");
    else if (run_time < 9999.9f)
        strcat(str_universe1, "-;\"");

    bsp_tjc_hmi_send_data((uint8_t *)str_universe1, strlen(str_universe1));
    vTaskDelay(20);
    memset(str_universe1, 0, sizeof(str_universe1));
}