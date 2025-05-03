#include "ospi_log_task.h"
#include "main_task.h"
#include "string.h"
#include "bsp_dwt.h"
#include "task.h"
#include "user_lib.h"
#include "fdcan.h"
#include "bsp_fdcan.h"
#include "fdcan_task.h"
#include "power_control.h"
#include "unitree_motor.h"
#include "dji_motor.h"
#include "dm_motor.h"
#include "buzzer_detect.h"
extern const char *BUILD_TIME;
// log---------------------
para_t log_para = {0};
catalog_t catalog = {0};
extern log_user_info_t log_user;
// count--------------------
uint32_t dwt_count_log;
float dwt_period_log;

fp32 dwt_code_log = 0;
static uint32_t dwt_code_log_count = 0;
// extern----------------------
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
extern float log_run_time;
//------------------

typedef struct
{
    uint32_t detect_sum;
    uint32_t detect_white_list;
} last_buzzer_detect_t;
last_buzzer_detect_t last_buzzer_detect;

uint16_t cpu_usage_count = 0;
void print_with_num(uint8_t *str, float period, uint8_t flag);
void log_detect();
uint8_t InfoBuffer[500];
uint8_t print_queue_get[256];
uint8_t log_queue_get[256];
float verf_volt;
extern QueueHandle_t print_queue;
extern QueueHandle_t log_queue;
extern uint32_t verf_buffer;

void ospi_log_task(void const *argument)
{

    ADD_PRINT("into ospi_log_task~\n");

    // bsp_clear_total_log();
    bsp_get_log_para(&log_para);
    while (log_para.log_total_index >= MAX_CATALOG)
    {
        PRINT("\n------OSPI FLASH IS FULL!!!!!!-----\n", 1);
        vTaskDelay(1000);
    }
    log_para.log_total_index++;
    log_para.write_point += SYSLOG_SIZE;
    /*记录下一次上电的数据*/
    bsp_set_log_para(&log_para);
    catalog.syslog_total_index = log_para.log_total_index - 1;
    catalog.syslog_write_point = log_para.write_point - SYSLOG_SIZE;
    memcpy(catalog.compile_time, BUILD_TIME, sizeof(catalog.compile_time));
    bsp_set_catalog(&catalog);
    bsp_get_catalog(&catalog);
    uint32_t count_ = 0;
    last_buzzer_detect.detect_sum = 0x0;

    acv.test_flag.log_init_down = 1;
    LOG_INFO("log_task finish init\n");
    while (1)
    {

        dwt_code_log = DWT_GetDeltaT(&dwt_code_log_count) - 0.001f;
        dwt_period_log = DWT_GetDeltaT(&dwt_count_log);
        log_detect();

        if (xQueueReceive(print_queue, print_queue_get, 1))
        {
            PRINT(print_queue_get, 1);
        }
        if (xQueueReceive(log_queue, log_queue_get, 1))
        {
            LOG_INFO(log_queue_get);
        }
        if (count_ > 100)
        {
            if (cpu_usage_count > 0)
            {
                print_with_num("cpu usage:  ", cpu_usage, 1);
                cpu_usage_count++;
            }
            if (cpu_usage_count > 10)
            {
                cpu_usage_count = 0;
            }

            count_ = 0;
        }
        count_++;

        /**********DATA TRACE**********/
        if (catalog.syslog_write_point < log_para.write_point - 100)
        {

            // LOG_INFO("test information!\n");
            // vTaskDelay(2000);
        }
        else if (catalog.syslog_write_point < log_para.write_point - 30)
        {
            LOG_INFO("LOG IS FULL!\n");
        }

        VAL_LIMIT(log_user.read_id, 0, MAX_CATALOG);
        if (log_user.user_update != 0)
        {
            switch (log_user.user_update)
            {

            case LOG_READ:
                PRINT("\n/************** SINGLE LOG **************/\n", 0);
                bsp_output_log(FLASH_SYSLOG_ZONE, log_user.read_id);
                break;
            case LOG_READ_THIS:
                uint16_t temp_num = catalog.syslog_total_index - log_user.read_id;
                if (catalog.syslog_total_index - log_user.read_id < 0)
                    temp_num = 0;
                VAL_LIMIT(temp_num, 0, MAX_CATALOG);
                PRINT("\n/************** SINGLE LOG **************/\n", 0);
                bsp_output_log(FLASH_SYSLOG_ZONE, temp_num);
                break;

            case CATALOG_READ:
                PRINT("\n/**************CATALOG OF TOTAL LOGS**************/\n", 0);
                bsp_output_log(FLASH_CATALOG_ZONE, catalog.syslog_total_index);
                break;
            case LOG_CLEAR:
                PRINT("/**************BEGIN OSPI FLASH CLEAR**************/\n", 0);
                bsp_clear_total_log();
                PRINT("/**************FINISH OSPI FLASH CLEAR**************/\n", 0);
                break;
            case DEBUG_TASK:
                float *dwt_periods[] = {&dwt_period_main, &dwt_period_fdcan, &dwt_period_ins, &dwt_period_referee, &dwt_period_calculate, &dwt_period_hmi};
                const char *task_names[] = {"main_task\ntask period: ", "fdcan_task\ntask period: ", "ins_task\ntask period: ", "referee_usart_task\ntask period: ", "calculate_task\ntask period: ", "hmi_task\ntask period: "};
                float *dwt_codes[] = {&dwt_code_main, &dwt_code_fdcan, &dwt_code_ins, &dwt_code_referee, &dwt_code_calculate, &dwt_code_hmi};

                for (int i = 0; i < 6; i++)
                {
                    if (*dwt_periods[i] == 0)
                        *dwt_periods[i] = 0.000001f;
                }

                PRINT("/****************RTOS TASK INFORMATION***************/\n", 0);
                vTaskList((char *)InfoBuffer);
                PRINT("任务名        任务状态 优先级  剩余栈  任务号 \r\n", 0);
                PRINT(InfoBuffer, 0);
                PRINT("B:阻塞  R:就绪  D:删除  S:暂停  X:运行 \r\n", 0);
                PRINT("/****************RTOS TASK RUNTIM********************/\n", 0);

                for (int i = 0; i < 6; i++)
                {
                    print_with_num(task_names[i], *dwt_periods[i], 1);
                    print_with_num("code period: ", *dwt_codes[i], 0);
                    print_with_num("task usage: ", *dwt_codes[i] / *dwt_periods[i] * 100, 0);
                }

                print_with_num("ospi_log_task\ntask period: ", dwt_period_log, 1);
                print_with_num("code period: ", dwt_code_log, 0);
                print_with_num("task usage: ", dwt_code_log / dwt_period_log * 100, 0);

                PRINT("/*******************CPU USAGE******************/\n", 0);
                print_with_num("cpu usage:  ", cpu_usage, 1);
                cpu_usage_count = 1;
                break;
            case DEBUG_START:
                acv.test_flag.debug_stop = 0;
                PRINT("\n------DEBUG START-----\n", 1);
                break;
            case DEBUG_STOP:
                PRINT("\n------DEBUG STOP-----\n", 1);
                acv.test_flag.debug_stop = 1;
                break;
            }
            log_user.user_update = 0;
        }
        DWT_GetDeltaT(&dwt_code_log_count);
        vTaskDelay(1);
    }
}
float pos_diff;
void print_with_num(uint8_t *str, float period, uint8_t flag)
{
    char temp_print_str[64];
    int int_part = floor(period);
    int frac_part = (float)(((float)period - floor(int_part)) * 100000.0f);

    // Ensure fractional part is positive
    if (frac_part < 0)
        frac_part = -frac_part;

    // Format: <str><int_part>.<frac_part:04d>\n
    snprintf(temp_print_str, sizeof(temp_print_str), "%s%d.%05d\n", str, int_part, frac_part);
    PRINT(temp_print_str, flag);
}

float dead_time[LOG_NUM] = {0};
void log_detect()
{
    static float last_joint_pos[4] = {0}, last_helm_pos[2] = {0};
    static uint8_t last_cap_error = 0, last_kill_myself = 0;
    static uint32_t last_can_psr[3] = {0};
    static uint8_t _power_flag = 0;
    static uint8_t _cap_abnormal_flag = 0;
    static uint8_t _cpu_usage_flag = 0;
    static uint8_t _motor_loss_rate_flag[6] = {0};

    if (dead_time[CPU_USAGE] < 1.0f)
    {
        dead_time[CPU_USAGE] += dwt_period_log;
    }
    else
    {
        if (cpu_usage > 88)
        {
            dead_time[CPU_USAGE] = 0;
            char cpu_usage_str[26];
            snprintf(cpu_usage_str, sizeof(cpu_usage_str), "cpu usage: %.2f%!!\n", cpu_usage);
            LOG_INFO(cpu_usage_str);
        }
    }
    if (acv.cap_state.cap_recv_msg.cap_vot < 4.5f &&
        acv.cap_state.cap_send_msg.use_cap == 1 &&
        buzzer_detect.detect_state_union.detect_target.cap_lose == 0 &&
        acv.cap_state.cap_recv_msg.error_flag == 0 &&
        _cap_abnormal_flag == 0)
    {
        _cap_abnormal_flag = 1;
        LOG_INFO("CAP abnormal not open!!!!!\n");
    }
    else
    {
        _cap_abnormal_flag = 0;
    }

    verf_volt = (float)verf_buffer / 4095 * 3.3f / 1.22f * 3.3f;
    if (verf_volt < 3.0f && _power_flag != 1)
    {
        _power_flag = 1;
        LOG_INFO("STM32 LOW VOLT!!!!!\n");
        // print_with_num("stm32 volt is: ", verf_volt, 1);
    }
    else if (verf_volt > 3.6f && _power_flag != 2)
    {
        _power_flag = 2;
        LOG_INFO("STM32 HIGN VOLT!!!!!\n");
        // print_with_num("stm32 volt is: ", verf_volt, 1);
    }
    else if (verf_volt > 3.1f && verf_volt < 3.5f && _power_flag != 3)
    {
        _power_flag = 3;
        LOG_INFO("STM32 VOLT OK!\n");
        // print_with_num("stm32 volt is: ", verf_volt, 1);
    }

    for (uint8_t i = 0; i < 8; i++)
    {

#if defined(DM_8009P_USED)

        if (i < 6)
        {
            if (dm_motor_state[i].loss_rate > 10 && _motor_loss_rate_flag[i] != 1)
            {
                char loss_rate_str[26];
                snprintf(loss_rate_str, sizeof(loss_rate_str), "motor%d loss rate: %.2f%!!\n", i, dm_motor_state[i].loss_rate);
                LOG_INFO(loss_rate_str);
                _motor_loss_rate_flag[i] = 1;
            }
            else if (dm_motor_state[i].loss_rate < 5 && _motor_loss_rate_flag[i] != 2)
            {

                _motor_loss_rate_flag[i] = 2;
            }
        }
#endif

        float temp = (i < 4) ? dm_motor_state[i + 2].dm_motor_feedback.Tcoil : (i < 6) ? dm_motor_state[i - 4].dm_motor_feedback.Tcoil
                                                                                       : dj_motor_state[i - 6].dji_motor_feedback.temperate;

        if (temp > 65)
        {
            dead_time[i] += dwt_period_log;
            if (dead_time[i] > 5.0f)
            {
                char log_message[50];
                snprintf(log_message, sizeof(log_message), "%s%d overheat\n",
                         (i < 4) ? "joint" : (i < 6) ? "helm"
                                                     : "wheel",
                         i % 4 + 1);
                LOG_INFO(log_message);
                dead_time[i] = 0;
            }
        }

        // pos_diff = (i < 4) ? fabs(last_joint_pos[i] - dm_motor_state[i + 2].dm_motor_feedback.pos) : (i < 6) ? fabs(last_helm_pos[i] - dm_motor_state[i - 4].dm_motor_feedback.pos)
        //                                                                                                      : 0;

        // if (pos_diff > 0.5f && log_run_time > 5.0f)
        // {
        //     char log_message[50];
        //     snprintf(log_message, sizeof(log_message), "%s%d pos MUTATION\n",
        //              (i < 4) ? "joint" : "helm", i % 4 + 1);
        //     LOG_INFO(log_message);
        // }

        // if (i < 4)

        //     last_joint_pos[i] = dm_motor_state[i + 2].dm_motor_feedback.pos;

        // else if (i < 6)
        //     last_helm_pos[i] = dm_motor_state[i - 4].dm_motor_feedback.pos;
    }

    if (fabs(dj_motor_state[0].dji_motor_feedback.feedback_current) > 1500.0f && buzzer_detect.detect_state_union.detect_target.dj_left_1)
        LOG_INFO("wheel1 control DISORDER\n");
    if (fabs(dj_motor_state[1].dji_motor_feedback.feedback_current) > 1500.0f && buzzer_detect.detect_state_union.detect_target.dj_right_1)
        LOG_INFO("wheel2 control DISORDER\n");

    if (acv.cap_state.cap_recv_msg.error_flag != last_cap_error)
    {
        LOG_INFO(acv.cap_state.cap_recv_msg.error_flag ? "cap ERROR\n" : "cap ok\n");
    }
    last_cap_error = acv.cap_state.cap_recv_msg.error_flag;

    if (acv.cap_state.cap_send_msg.kill_myself != last_kill_myself)
    {
        LOG_INFO(acv.cap_state.cap_send_msg.kill_myself ? "CAP USER REMAKE!\n" : "cap no remake\n");
    }
    last_kill_myself = acv.cap_state.cap_send_msg.kill_myself;

    for (uint8_t i = 0; i < 3; i++)
    {
        uint32_t psr = (i == 0) ? hfdcan1.Instance->PSR : (i == 1) ? hfdcan2.Instance->PSR
                                                                   : hfdcan3.Instance->PSR;
        if ((psr & 0X00F0) == 0x00E0 && (last_can_psr[i] & 0X00F0) != 0x00E0)
        {
            char log_message[50];
            snprintf(log_message, sizeof(log_message), "CAN%d busoff!\n", i + 1);
            LOG_INFO(log_message);
            snprintf(log_message, sizeof(log_message), "CAN%d RESET!!!!\n", i + 1);
            LOG_INFO(log_message);
            HAL_FDCAN_Init((i == 0) ? &hfdcan1 : (i == 1) ? &hfdcan2
                                                          : &hfdcan3);
            bsp_fdcan_filterinit((i == 0) ? FDCAN1_DEV : (i == 1) ? FDCAN2_DEV
                                                                  : FDCAN3_DEV);
        }
        else if ((last_can_psr[i] & 0X00F0) == 0x00E0 && (psr & 0X00F0) != 0x00E0)
        {
            char log_message[50];
            snprintf(log_message, sizeof(log_message), "CAN%d ok!\n", i + 1);
            LOG_INFO(log_message);
        }
        last_can_psr[i] = psr;
    }

    if (isnan(acv.sensor_state.ins_angle[0]) || isnan(acv.leg_wheel_caculate.leg_wheel_state.v_kf) || isinf(acv.leg_wheel_caculate.leg_wheel_state.v_kf))
    {
        char log_message[50];
        snprintf(log_message, sizeof(log_message), "%s IS %s!\n",
                 isnan(acv.sensor_state.ins_angle[0]) ? "IMU" : "V_kalman",
                 isnan(acv.sensor_state.ins_angle[0]) ? "NAN" : "INF");
        LOG_INFO(log_message);
        LOG_INFO("SYSTEM RESET!!!!\n");
        NVIC_SystemReset();
        __set_FAULTMASK(1);
    }

    if (last_buzzer_detect.detect_sum != buzzer_detect.detect_state_union.loss_sum)
    {
        const char *component_names[] = {
            "joint1", "joint2", "joint3", "joint4", "helm1", "helm2",
            "wheel1", "wheel2", "cap", "rc", "referee", "gimbal", "tof"};

        for (uint8_t i = 0; i < 13; ++i)
        {
            if (((last_buzzer_detect.detect_sum ^ buzzer_detect.detect_state_union.loss_sum) & (1 << i)) != 0)
            {
                if ((buzzer_detect.detect_state_union.loss_sum & (1 << i)) != 0)
                {
                    char log_message[50];
                    snprintf(log_message, sizeof(log_message), "%s loss!!\n", component_names[i]);
                    LOG_INFO(log_message);
                }
                else
                {
                    char log_message[50];
                    snprintf(log_message, sizeof(log_message), "%s connect!!\n", component_names[i]);
                    LOG_INFO(log_message);
                }
            }
        }

        if (buzzer_detect.detect_state_union.loss_sum == 0)
        {
            LOG_INFO("ALL ONLINE\n");
        }
    }
    last_buzzer_detect.detect_sum = buzzer_detect.detect_state_union.loss_sum;
}