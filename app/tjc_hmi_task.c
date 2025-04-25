#include "tjc_hmi_task.h"
#include "bsp_tjc_hmi.h"
#include "bsp_dwt.h"
#include "buzzer_detect.h"
#include "cmsis_os.h"
#include "string.h"
#include "fdcan_task.h"
#include "power_control.h"
#include "main_task.h"
typedef struct
{
    uint32_t detect_sum;
    uint32_t detect_white_list;
} last_buzzer_detect_t;
last_buzzer_detect_t last_buzzer_detect;

float convert_time_hmi1;
float convert_time_hmi2;
void hmi_task(void const *argument)
{
    vTaskDelay(1000);
    bsp_tjc_hmi_init();

    while (1)
    {
        // MaxUserPower
        char str_p_set[20] = {"x1.val="};
        char num1_str[10] = {0};
        itoa((int)(MaxUserPower * 100), num1_str, 10);
        strcat(str_p_set, num1_str);
        bsp_tjc_hmi_send_data((uint8_t *)str_p_set, strlen(str_p_set));
        vTaskDelay(10);
        // char str_p_set_curb[20] = {"add s0.id,0,"};
        // itoa((int)MaxUserPower, num1_str, 10);
        // strcat(str_p_set_curb, num1_str);
        // bsp_tjc_hmi_send_data((uint8_t *)str_p_set_curb, strlen(str_p_set));
        // vTaskDelay(10);

        char str_p_pre[20] = {"x0.val="};
        char num2_str[10] = {0};
        itoa((int)(acv.sensor_state.power_cali * 100), num2_str, 10);
        strcat(str_p_pre, num2_str);
        bsp_tjc_hmi_send_data((uint8_t *)str_p_pre, strlen(str_p_pre));
        vTaskDelay(10);

        if (buzzer_detect.detect_state_union.loss_sum == 0)
        {
            char str[128] = {"g0.txt=\""};
            strcat(str, "OK\"");
            bsp_tjc_hmi_send_data((uint8_t *)str, strlen(str));
            vTaskDelay(10);
            bsp_tjc_hmi_send_data((uint8_t *)"t0.bco=20424", sizeof("t0.bco=20424") - 1); // ÂÌÉ«
        }
        else
        {
            convert_time_hmi1 = 0;
            char str[128] = {"g0.txt=\""};

            if (buzzer_detect.detect_state_union.detect_target.rc_lose == 1)
                strcat(str, "rc,");
            if (buzzer_detect.detect_state_union.detect_target.go_left_1 == 1)
                strcat(str, "joint1,");
            if (buzzer_detect.detect_state_union.detect_target.go_left_2 == 1)
                strcat(str, "joint2,");
            if (buzzer_detect.detect_state_union.detect_target.go_right_1 == 1)
                strcat(str, "joint3,");
            if (buzzer_detect.detect_state_union.detect_target.go_right_2 == 1)
                strcat(str, "joint4,");
            if (buzzer_detect.detect_state_union.detect_target.dm_left_1 == 1)
                strcat(str, "helm1,");
            if (buzzer_detect.detect_state_union.detect_target.dm_right_1 == 1)
                strcat(str, "helm2,");
            if (buzzer_detect.detect_state_union.detect_target.dj_left_1 == 1)
                strcat(str, "wheel1,");
            if (buzzer_detect.detect_state_union.detect_target.dj_right_1 == 1)
                strcat(str, "wheel2,");
            if (buzzer_detect.detect_state_union.detect_target.cap_lose == 1)
                strcat(str, "cap,");

            strcat(str, "\"");
            bsp_tjc_hmi_send_data((uint8_t *)str, strlen(str));
            vTaskDelay(10);
            bsp_tjc_hmi_send_data((uint8_t *)"t0.bco=63488", sizeof("t0.bco=63488") - 1); // ºìÉ«
        }

        // last_buzzer_detect.detect_sum = buzzer_detect.detect_state_union.loss_sum;
        // last_buzzer_detect.detect_white_list = buzzer_detect.white_list;
        vTaskDelay(10);
    }
}