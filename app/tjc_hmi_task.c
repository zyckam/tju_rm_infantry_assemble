#include "tjc_hmi_task.h"
#include "bsp_tjc_hmi.h"
#include "bsp_dwt.h"
#include "buzzer_detect.h"
#include "cmsis_os.h"
#include "string.h"
#include "fdcan_task.h"
#include "power_control.h"
#include "main_task.h"
#include "compile_time.h"
#include "unitree_motor.h"
#include "dji_motor.h"
#include "dm_motor.h"
#include "fdcan.h"

static void log_info(uint8_t *log_str, float run_time);
extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;
typedef struct
{
    uint32_t detect_sum;
    uint32_t detect_white_list;
} last_buzzer_detect_t;
last_buzzer_detect_t last_buzzer_detect;

float run_time = 0;
float dwt_period_hmi = 0;
uint32_t dwt_count_hmi = 0;

float connect_detect_count = 0;
uint8_t first_offline = 0;
float offline_threadhold = 0.5f;

char run_time_str[20] = {0};
char str_universe1[90] = {""};
void hmi_task(void const *argument)
{
    vTaskDelay(200);
    bsp_tjc_hmi_init();
    strcat(str_universe1, "page1.t0.txt+=\"");
    strcat(str_universe1, BUILD_TIME);
    strcat(str_universe1, "------;\"");
    bsp_tjc_hmi_send_data((uint8_t *)str_universe1, strlen(str_universe1));
    vTaskDelay(20);
    memset(str_universe1, 0, sizeof(str_universe1));
    vTaskDelay(1000);
    while (1)
    {
        dwt_period_hmi = DWT_GetDeltaT(&dwt_count_hmi);
        run_time = DWT_GetTimeline_s();
        /****************PAGE1********************/
        log_detect();
        /****************PAGE0********************/
        // 功率设置值
        char str_p_set[20] = {"x1.val="};
        char num1_str[10] = {0};
        itoa((int)(MaxUserPower * 100), num1_str, 10);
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

        // 离线检测
        if (buzzer_detect.detect_state_union.loss_sum == 0)
        {
            first_offline = 0;
            connect_detect_count = 0;
            char str[32] = {"page0.g0.txt=\""};
            strcat(str, "OK\"");
            bsp_tjc_hmi_send_data((uint8_t *)str, strlen(str));
            vTaskDelay(10);
            bsp_tjc_hmi_send_data((uint8_t *)"page0.t0.bco=20424", sizeof("page0.t0.bco=20424") - 1); // 绿色
        }
        else
        {
            connect_detect_count += dwt_period_hmi;
            if (first_offline == 0)
            {
                offline_threadhold = 0.5f;
            }
            else
            {
                offline_threadhold = 3.0f;
            }

            if (connect_detect_count > offline_threadhold)
            {
                first_offline = 1;
                connect_detect_count = 0;
                if (buzzer_detect.detect_state_union.detect_target.rc_lose == 1)
                    log_info("rc loss!----", run_time);
                if (buzzer_detect.detect_state_union.detect_target.go_left_1 == 1)
                    log_info("J1 loss!----", run_time);
                if (buzzer_detect.detect_state_union.detect_target.go_left_2 == 1)
                    log_info("J2 loss!----", run_time);
                if (buzzer_detect.detect_state_union.detect_target.go_right_1 == 1)
                    log_info("J3 loss!----", run_time);
                if (buzzer_detect.detect_state_union.detect_target.go_right_2 == 1)
                    log_info("J4 loss!----", run_time);
                if (buzzer_detect.detect_state_union.detect_target.dm_left_1 == 1)
                    log_info("H1 loss!----", run_time);
                if (buzzer_detect.detect_state_union.detect_target.dm_right_1 == 1)
                    log_info("H2 loss!----", run_time);
                if (buzzer_detect.detect_state_union.detect_target.dj_left_1 == 1)
                    log_info("W1 loss!----", run_time);
                if (buzzer_detect.detect_state_union.detect_target.dj_right_1 == 1)
                    log_info("W2 loss!----", run_time);
                if (buzzer_detect.detect_state_union.detect_target.cap_lose == 1)
                    log_info("CAP loss!---", run_time);
            }
            // char str[128] = {"page0.g0.txt=\""};
            // if (buzzer_detect.detect_state_union.detect_target.rc_lose == 1)
            //     strcat(str, "rc,");
            // if (buzzer_detect.detect_state_union.detect_target.go_left_1 == 1)
            //     strcat(str, "joint1,");
            // if (buzzer_detect.detect_state_union.detect_target.go_left_2 == 1)
            //     strcat(str, "joint2,");
            // if (buzzer_detect.detect_state_union.detect_target.go_right_1 == 1)
            //     strcat(str, "joint3,");
            // if (buzzer_detect.detect_state_union.detect_target.go_right_2 == 1)
            //     strcat(str, "joint4,");
            // if (buzzer_detect.detect_state_union.detect_target.dm_left_1 == 1)
            //     strcat(str, "helm1,");
            // if (buzzer_detect.detect_state_union.detect_target.dm_right_1 == 1)
            //     strcat(str, "helm2,");
            // if (buzzer_detect.detect_state_union.detect_target.dj_left_1 == 1)
            //     strcat(str, "wheel1,");
            // if (buzzer_detect.detect_state_union.detect_target.dj_right_1 == 1)
            //     strcat(str, "wheel2,");
            // if (buzzer_detect.detect_state_union.detect_target.cap_lose == 1)
            //     strcat(str, "cap,");

            // strcat(str, "\"");
            // bsp_tjc_hmi_send_data((uint8_t *)str, strlen(str));
            // vTaskDelay(10);
            // bsp_tjc_hmi_send_data((uint8_t *)"page0.t0.bco=63488", sizeof("page0.t0.bco=63488") - 1); // 红色
        }

        vTaskDelay(10);
    }
}
// "Joint1 overheat!",
//     "Joint2 overheat!",
//     "Joint3 overheat!",
//     "Joint4 overheat!",
//     "Helm1  overheat!",
//     "Helm2  overheat!",
//     "Wheel1 overheat!",
//     "Wheel2 overheat!",
/******LOG******/

char cap_error_log[13] = {"Cap error!--"};
char power_error_log[13] = {"Power error-"};
// char can_busoff_log[30] = {"Fdcanx is busoff, restart!"};
char nan_imu_log[13] = {"IMU has NAN!"};
float dead_time[11];
void log_detect()
{

    float real_power = 0;
    for (uint8_t i = 0; i < 4; i++)
    {
        if (GO_8010_recv[i].Temp > 65)
        {

            dead_time[i] += dwt_period_hmi;
            if (dead_time[i] > 2.0f)
            {
                char temp_str[30] = {0};
                char temp_str_num[1] = {0};
                strcat(temp_str, "J");
                itoa(i, temp_str_num, 10);
                strcat(temp_str, temp_str_num);
                strcat(temp_str, " heat!");
                log_info(temp_str, run_time);
                dead_time[i] = 0;
            }
        }
    }
    for (uint8_t i = 4; i < 6; i++)
    {
        if (dm_motor_state[i - 4].dm_motor_feedback.Tcoil > 65)
        {
            dead_time[i] += dwt_period_hmi;
            if (dead_time[i] > 2.0f)
            {
                char temp_str[30] = {0};
                char temp_str_num[1] = {0};
                strcat(temp_str, "H");
                itoa(i - 4, temp_str_num, 10);
                strcat(temp_str, temp_str_num);
                strcat(temp_str, "  heat!");
                log_info(temp_str, run_time);
                dead_time[i] = 0;
            }
        }
    }
    for (uint8_t i = 6; i < 8; i++)
    {
        if (dj_motor_state[i - 4].dji_motor_feedback.temperate > 65)
        {
            dead_time[i] += dwt_period_hmi;
            if (dead_time[i] > 2.0f)
            {
                char temp_str[30] = {0};
                char temp_str_num[1] = {0};
                strcat(temp_str, "W");
                itoa(i - 6, temp_str_num, 10);
                strcat(temp_str, temp_str_num);
                strcat(temp_str, " heat!");
                log_info(temp_str, run_time);
                dead_time[i] = 0;
            }
        }
    }

    if (acv.cap_state.cap_recv_msg.error_flag == 1)
    {
        dead_time[CAP_ERROR] += dwt_period_hmi;
        if (dead_time[CAP_ERROR] > 2.0f)
        {
            log_info(cap_error_log, run_time);
            dead_time[CAP_ERROR] = 0;
        }
    }

    if (fabs(power_data.Motors_AllPin - real_power) > 15.0f)
    {
        dead_time[POWER_ERROR] += dwt_period_hmi;
        if (dead_time[POWER_ERROR] > 3.0f)
        {
            log_info(power_error_log, run_time);
            dead_time[POWER_ERROR] = 0;
        }
    }

    if (hfdcan1.Instance->PSR & 0X00E0)
    {
        dead_time[FDCAN1_BUSOFF] += dwt_period_hmi;
        if (dead_time[FDCAN1_BUSOFF] > 2.0f)
        {
            log_info("CAN1 busoff!", run_time);
            dead_time[FDCAN1_BUSOFF] = 0;
        }
    }
    if (hfdcan2.Instance->PSR & 0X00E0)
    {
        dead_time[FDCAN2_BUSOFF] += dwt_period_hmi;
        if (dead_time[FDCAN2_BUSOFF] > 2.0f)
        {
            log_info("CAN2 busoff!", run_time);
            dead_time[FDCAN2_BUSOFF] = 0;
        }
    }
    if (hfdcan3.Instance->PSR & 0X00E0)
    {
        dead_time[FDCAN3_BUSOFF] += dwt_period_hmi;
        if (dead_time[FDCAN3_BUSOFF] > 2.0f)
        {
            log_info("CAN3 busoff!", run_time);
            dead_time[FDCAN3_BUSOFF] = 0;
        }
    }
    if (isnan(acv.sensor_state.ins_angle[0]))
    {
        dead_time[NAN_IMU] += dwt_period_hmi;
        if (dead_time[NAN_IMU] > 2.0f)
        {
            log_info(nan_imu_log, run_time);
            dead_time[NAN_IMU] = 0;
        }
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