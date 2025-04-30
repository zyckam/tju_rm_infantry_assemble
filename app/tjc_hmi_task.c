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
#include "bsp_fdcan.h"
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

static uint32_t dwt_code_hmi_count = 0;
fp32 dwt_code_hmi = 0;

char run_time_str[20] = {0};
char str_universe1[90] = {""};
void hmi_task(void const *argument)
{
    PRINT("into hmi_task~\n", 1);
    vTaskDelay(200);
    bsp_tjc_hmi_init();
    strcat(str_universe1, "page1.t0.txt+=\"");
    strcat(str_universe1, BUILD_TIME);
    strcat(str_universe1, "------;\"");
    bsp_tjc_hmi_send_data((uint8_t *)str_universe1, strlen(str_universe1));
    vTaskDelay(20);
    memset(str_universe1, 0, sizeof(str_universe1));
    vTaskDelay(1000);
    last_buzzer_detect.detect_sum = 0x7fff;
    LOG_INFO("hmi_task finish init\n");
    while (1)
    {
        DWT_GetDeltaT(&dwt_code_hmi_count);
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
        if (last_buzzer_detect.detect_sum != buzzer_detect.detect_state_union.loss_sum)
        {
            for (uint8_t i = 0; i < 32; ++i)
            {
                if (((last_buzzer_detect.detect_sum ^ buzzer_detect.detect_state_union.loss_sum) & ((1 << i))) == (1 << i))
                {
                    switch (i)
                    {

                    case JOINT1:

                        if (buzzer_detect.detect_state_union.detect_target.joint1 == 1)
                        {
                            LOG_INFO("joint1 is loss!!\n");
                            log_info("J1 loss!----", run_time);
                        }
                        else
                        {
                            LOG_INFO("joint1 connect!!\n");
                            log_info("J1 connect!----", run_time);
                        }
                        break;
                    case JOINT2:
                        if (buzzer_detect.detect_state_union.detect_target.joint2 == 1)
                        {
                            LOG_INFO("joint2 is loss!!\n");
                            log_info("J2 loss!----", run_time);
                        }
                        else
                        {
                            LOG_INFO("joint2 connect!!\n");
                            log_info("J2 connect!----", run_time);
                        }
                        break;
                    case JOINT3:
                        if (buzzer_detect.detect_state_union.detect_target.joint3 == 1)
                        {
                            LOG_INFO("joint3 is loss!!\n");
                            log_info("J3 loss!----", run_time);
                        }
                        else
                        {
                            LOG_INFO("joint2 connect!!\n");
                            log_info("J3 connect!----", run_time);
                        }
                        break;
                    case JOINT4:
                        if (buzzer_detect.detect_state_union.detect_target.joint4 == 1)
                        {
                            LOG_INFO("joint4 is loss!!\n");
                            log_info("J4 loss!----", run_time);
                        }
                        else
                        {
                            LOG_INFO("joint4 connect!!\n");
                            log_info("J4 connect!----", run_time);
                        }
                        break;
                    case DM_LEFT_1:
                        if (buzzer_detect.detect_state_union.detect_target.dm_left_1 == 1)
                        {
                            LOG_INFO("helm1 is loss!!\n");
                            log_info("H1 loss!----", run_time);
                        }
                        else
                        {
                            LOG_INFO("helm1 connect!!\n");
                            log_info("H1 connect!----", run_time);
                        }
                        break;
                    case DM_RIGHT_1:
                        if (buzzer_detect.detect_state_union.detect_target.dm_right_1 == 1)
                        {
                            LOG_INFO("helm2 is loss!!\n");
                            log_info("H2 loss!----", run_time);
                        }
                        else
                        {
                            LOG_INFO("helm2 connect!!\n");
                            log_info("H2 connect!----", run_time);
                        }
                        break;
                    case DJ_LEFT_1:
                        if (buzzer_detect.detect_state_union.detect_target.dj_left_1 == 1)
                        {
                            LOG_INFO("wheel1 is loss!!\n");
                            log_info("W1 loss!----", run_time);
                        }
                        else
                        {
                            LOG_INFO("wheel1 connect!!\n");
                            log_info("w1 connect!----", run_time);
                        }
                        break;
                    case DJ_RIGHT_1:
                        if (buzzer_detect.detect_state_union.detect_target.dj_right_1 == 1)
                        {
                            LOG_INFO("wheel2 is loss!!\n");
                            log_info("W2 loss!----", run_time);
                        }
                        else
                        {
                            LOG_INFO("wheel2 connect!!\n");
                            log_info("w2 connect!----", run_time);
                        }
                        break;
                    case CAP_LOSE:
                        if (buzzer_detect.detect_state_union.detect_target.cap_lose == 1)
                        {
                            LOG_INFO("cap is loss!!\n");
                            log_info("CAP loss!---", run_time);
                        }
                        else
                        {
                            LOG_INFO("cap connect!!\n");
                            log_info("CAP connect---", run_time);
                        }
                        break;
                    case RC_LOSE:
                        if (buzzer_detect.detect_state_union.detect_target.rc_lose == 1)
                        {
                            LOG_INFO("rc is loss!!\n");
                            log_info("rc loss!----", run_time);
                        }
                        else
                        {
                            LOG_INFO("rc connect!!\n");
                            log_info("rc connect!----", run_time);
                        }
                        break;
                    case REFEREE_LOSE:
                        if (buzzer_detect.detect_state_union.detect_target.referee_lose == 1)
                        {
                            LOG_INFO("referee loss!!\n");
                            log_info("referee loss!----", run_time);
                        }
                        else
                        {
                            LOG_INFO("referee connect!!\n");
                            log_info("referee connect!----", run_time);
                        }
                        break;
                    case GIMBAL_LOSE:
                        if (buzzer_detect.detect_state_union.detect_target.gimbal_lose == 1)
                        {
                            LOG_INFO("gimbal loss!!\n");
                            log_info("gimbal loss!----", run_time);
                        }
                        else
                        {
                            LOG_INFO("gimbal connect!!\n");
                            log_info("gimbal connect!----", run_time);
                        }
                        break;
                    case TOF_LOSS:
                        if (buzzer_detect.detect_state_union.detect_target.gimbal_lose == 1)
                        {
                            LOG_INFO("tof loss!!\n");
                            log_info("tof loss!----", run_time);
                        }
                        else
                        {
                            LOG_INFO("tof connect!!\n");
                            log_info("tof connect!----", run_time);
                        }
                        break;

                    case PERIOD_DISORDER:

                        break;

                    default:
                        break;
                    }
                }
            }

            // 离线检测
            if (buzzer_detect.detect_state_union.loss_sum == 0)
            {
                LOG_INFO("ALL ONLINE\n");

                char str[32] = {"page0.g0.txt=\""};
                strcat(str, "OK\"");
                bsp_tjc_hmi_send_data((uint8_t *)str, strlen(str));
                vTaskDelay(10);
                bsp_tjc_hmi_send_data((uint8_t *)"page0.t0.bco=20424", sizeof("page0.t0.bco=20424") - 1); // 绿色
            }
        }
        last_buzzer_detect.detect_sum = buzzer_detect.detect_state_union.loss_sum;
        dwt_code_hmi = DWT_GetDeltaT(&dwt_code_hmi_count);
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
                switch (i)
                {
                case 0:
                    LOG_INFO("joint1 overheat\n");
                    break;
                case 1:
                    LOG_INFO("joint2 overheat\n");
                    break;
                case 2:
                    LOG_INFO("joint3 overheat\n");
                    break;
                case 3:
                    LOG_INFO("joint4 overheat\n");
                    break;
                }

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
                switch (i)
                {
                case 4:
                    LOG_INFO("helm1 overheat\n");
                    break;
                case 5:
                    LOG_INFO("helm2 overheat\n");
                    break;
                }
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
                switch (i)
                {
                case 4:
                    LOG_INFO("wheel1 overheat\n");
                    break;
                case 5:
                    LOG_INFO("wheel2 overheat\n");
                    break;
                }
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

    static uint8_t last_cap_error = 0;
    if (acv.cap_state.cap_recv_msg.error_flag != last_cap_error)
    {
        if (acv.cap_state.cap_recv_msg.error_flag == 1)
        {
            LOG_INFO("cap error\n");
            log_info(cap_error_log, run_time);
        }
        else
        {
            LOG_INFO("cap ok\n");
        }
    }
    last_cap_error = acv.cap_state.cap_recv_msg.error_flag;

    if (fabs(power_data.Motors_AllPin - real_power) > 15.0f)
    {
        dead_time[POWER_ERROR] += dwt_period_hmi;
        if (dead_time[POWER_ERROR] > 3.0f)
        {
            log_info(power_error_log, run_time);
            dead_time[POWER_ERROR] = 0;
        }
    }
    static uint32_t last_can_psr[3] = {0};

    if ((hfdcan1.Instance->PSR & 0X00F0 == 0x00E0) && (last_can_psr[0] & 0X00F0 != 0x00E0))
    {
        LOG_INFO("CAN1 busoff!\n");
        LOG_INFO("CAN1 RESET!!!!\n");
        log_info("CAN1 busoff!", run_time);
        HAL_FDCAN_Init(&hfdcan1);
        bsp_fdcan_filterinit(FDCAN1_DEV);
    }
    else if ((last_can_psr[0] & 0X00F0 == 0x00E0) && (hfdcan1.Instance->PSR & 0X00F0 != 0x00E0))
    {
        LOG_INFO("CAN1 ok!\n");
    }

    if ((hfdcan2.Instance->PSR & 0X00F0 == 0x00E0) && (last_can_psr[1] & 0X00F0 != 0x00E0))
    {
        LOG_INFO("CAN2 busoff!\n");
        LOG_INFO("CAN2 RESET!!!!\n");
        log_info("CAN2 busoff!", run_time);
        HAL_FDCAN_Init(&hfdcan2);
        bsp_fdcan_filterinit(FDCAN2_DEV);
    }
    else if ((last_can_psr[1] & 0X00F0 == 0x00E0) && (hfdcan2.Instance->PSR & 0X00F0 != 0x00E0))
    {
        LOG_INFO("CAN2 ok!\n");
    }

    if ((hfdcan3.Instance->PSR & 0X00F0 == 0x00E0) && (last_can_psr[2] & 0X00F0 != 0x00E0))
    {
        LOG_INFO("CAN3 busoff!\n");
        LOG_INFO("CAN3 RESET!!!!\n");
        log_info("CAN3 busoff!", run_time);
        HAL_FDCAN_Init(&hfdcan3);
        bsp_fdcan_filterinit(FDCAN3_DEV);
    }
    else if ((last_can_psr[2] & 0X00F0 == 0x00E0) && (hfdcan3.Instance->PSR & 0X00F0 != 0x00E0))
    {
        LOG_INFO("CAN3 ok!\n");
    }
    last_can_psr[0] = hfdcan1.Instance->PSR;
    last_can_psr[1] = hfdcan2.Instance->PSR;
    last_can_psr[2] = hfdcan2.Instance->PSR;

    if (isnan(acv.sensor_state.ins_angle[0]))
    {
        dead_time[NAN_IMU] += dwt_period_hmi;
        if (dead_time[NAN_IMU] > 2.0f)
        {
            LOG_INFO("IMU IS NAN!\n");
            LOG_INFO("SYSTEM RESET!!!!\n");
            log_info(nan_imu_log, run_time);
            dead_time[NAN_IMU] = 0;
            NVIC_SystemReset();
            __set_FAULTMASK(1);
        }
    }
    if (isnan(acv.leg_wheel_caculate.leg_wheel_state.v_kf) || isinf(acv.leg_wheel_caculate.leg_wheel_state.v_kf))
    {
        LOG_INFO("V_kalman IS NAN!\n");
        LOG_INFO("SYSTEM RESET!!!!\n");
        NVIC_SystemReset();
        __set_FAULTMASK(1);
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