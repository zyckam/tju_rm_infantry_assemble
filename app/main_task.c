/*
total logic code there
*/

#include "main_task.h"
#include "cmsis_os.h"
#include "para_config.h"
#include "tof_sense.h"
#include "buzzer_detect.h"
#include "bsp_dwt.h"
#include "bsp_fdcan.h"
#include "power_control.h"
#include "ospi_log_task.h"
#include "bsp_rc.h"
#include "TD.h"
#include "referee.h"
#include "dji_motor.h"
static fp32 motor_ecd_to_angle_change(uint16_t ecd, const uint16_t offset_ecd);
assemble_chassis_t acv =
    {
        .rc_mode = NO_CURRENT_MODE,
        .chassis_config.joint_config = {JOINT_LEFT1, JOINT_LEFT2, JOINT_RIGHT1, JOINT_RIGHT2},
        .chassis_config.helm_config = {HELM_LEFT1, HELM_RIGHT1},
        .chassis_config.wheel_config = {WHEEL_LEFT1, WHEEL_RIGHT1},
        .chassis_config.chassis_para_config = {CHASSIS_PARA_CONFIG},
        .leg_wheel_caculate.lqr_para = {LQR_PARA_CONFIG, LQR_PARA_FOUR_CONFIG, LQR_PARA_UPSTAIR_CONFIG},
        .leg_wheel_caculate.gravity_fit_pid = {GRAV_FIT_PID},
        .leg_wheel_caculate.leg_vertical_pid = {LEFT_LEG_VERTICAL_PID, RIGHT_LEG_VERTICAL_PID},
        .leg_wheel_caculate.leg_vertical_v_pid = {LEFT_LEG_VERTICAL_V_PID, RIGHT_LEG_VERTICAL_V_PID},
        .leg_wheel_caculate.leg_roll_pid = {LEG_ROLL_PID},
        .leg_wheel_caculate.leg_wheel_state.leg_height_set = {0.22f, 0.22f},
        .helm_omni_state.wheel_speed_pid = {LEFT_WHEEL_PID, RIGHT_WHEEL_PID},
        .helm_omni_state.helm_angle_pid = {LEFT_HELM_PID, RIGHT_HELM_PID},
        .helm_omni_state.init_speed = 1.7f,
        .chassis_follow_pid = {CHASSIS_FOLLOW_PID},
        .chassis_follow_v_pid = {CHASSIS_FOLLOW_V_PID},
        .leg_wheel_caculate.leg_consistant_pid = {LEG_CONSISTANT_PID},
        .test_flag.no_lift_test = 0,
        .test_flag.no_gimbal_mode = 1,
};
#define LEG_TD_R 1
uint32_t dwt_count_main;
float dwt_period_main;

fp32 dwt_code_main = 0;
static uint32_t dwt_code_count = 0;
extern QueueHandle_t print_queue;
void control_data_update(assemble_chassis_t *A);
void main_task(void const *argument)
{
    RC_restart(36);
    ADD_PRINT("into main_task~\n");
    buzzer_detect_init();
    TD_init(&filter_user.leg_height_set_td, LEG_TD_R, 2, 0.001f, 0.2f);
    control_init(&acv);
    while (acv.init_state.device_online.rc_online == 0)
    {
        dwt_period_main = DWT_GetDeltaT(&dwt_count_main);
        vTaskDelay(1);
    };

    while (acv.init_state.device_online.chassis_online == 0)
    {
        dwt_period_main = DWT_GetDeltaT(&dwt_count_main);
        vTaskDelay(1);
    };

    uint32_t system_clock = osKernelSysTick();
    while (1)
    {
        DWT_GetDeltaT(&dwt_code_count);
        dwt_period_main = DWT_GetDeltaT(&dwt_count_main);

        // taskENTER_CRITICAL();
        /*account to */
        control_data_update(&acv);
        rc_mode_update(&acv);
        acv_control_set(&acv);
        // buzzer_warning(dwt_period_main);
        // taskEXIT_CRITICAL();

        dwt_code_main = DWT_GetDeltaT(&dwt_code_count);
        vTaskDelayUntil(&system_clock, 1);
    }
}
void control_init(assemble_chassis_t *A)
{
#if defined(GIMBAL_RC_OLD)
    A->rc_data = get_gimbal_control_point();
#else
    A->rc_data = get_remote_control_point();
#endif
    A->sensor_state.ins_angle = get_angle_data_point();
    A->sensor_state.ins_gyro = get_gyro_data_point();
    A->sensor_state.ins_accl = get_accel_data_point();
    A->sensor_state.tof_distance = get_tof_distance_point(TOF_ID - 1);
}

void control_data_update(assemble_chassis_t *A)
{

    if (A->init_state.device_online.referee_online == 1)
    {
        A->hardware_set.power_limit = referee_data.robot_status.chassis_power_limit;
        A->hardware_set.power_buffer = (float)referee_data.power_heat.buffer_energy;
        if (A->hardware_set.power_buffer < 30)
            A->hardware_set.buffer_rate = (float)A->hardware_set.power_buffer / 30;
        else
            A->hardware_set.buffer_rate = 1;
    }

    else
    {
        A->hardware_set.power_limit = 50;
        A->hardware_set.power_buffer = 60;
        A->hardware_set.buffer_rate = A->hardware_set.power_buffer / 60;
    }

    static uint32_t last_can_psr[3] = {0};
    for (uint8_t i = 0; i < 3; i++)
    {
        uint32_t psr = (i == 0) ? hfdcan1.Instance->PSR : (i == 1) ? hfdcan2.Instance->PSR
                                                                   : hfdcan3.Instance->PSR;
        if ((psr & 0X00F0) == 0x00E0 && (last_can_psr[i] & 0X00F0) != 0x00E0)
        {
            // char log_message[50];
            // snprintf(log_message, sizeof(log_message), "CAN%d busoff!\n", i + 1);
            // LOG_INFO(log_message);
            // snprintf(log_message, sizeof(log_message), "CAN%d RESET!!!!\n", i + 1);
            // LOG_INFO(log_message);
            HAL_FDCAN_Init((i == 0) ? &hfdcan1 : (i == 1) ? &hfdcan2
                                                          : &hfdcan3);
            bsp_fdcan_filterinit((i == 0) ? FDCAN1_DEV : (i == 1) ? FDCAN2_DEV
                                                                  : FDCAN3_DEV);
        }

        last_can_psr[i] = psr;
    }

    if (isnan(acv.sensor_state.ins_angle[0]) || isnan(acv.leg_wheel_caculate.leg_wheel_state.v_kf) || isinf(acv.leg_wheel_caculate.leg_wheel_state.v_kf))
    {
        NVIC_SystemReset();
        __set_FAULTMASK(1);
    }
}
void rc_mode_update(assemble_chassis_t *A)
{

    static uint8_t last_rc_mode = NO_CURRENT_MODE;
    if (A->debug_mode == 0)
    {
        if (switch_is_down(A->rc_data->rc.s[RIGHT_CHANNEL])) // no current mode
        {
            A->rc_mode = NO_CURRENT_MODE;
        }
        else if (switch_is_mid(A->rc_data->rc.s[RIGHT_CHANNEL])) // four wheel normal car
        {
            if (A->rc_data->rc.ch[ROLLER_ROCKONG_CHANNEL] < -600)
            {
                A->test_flag.turn_around = 1;
            }
            if (A->test_flag.turn_around == 0)
            {
                A->rc_mode = WHEEL_NORMAL_MODE;
                if (roller_is_down(A->rc_data->rc.ch[ROLLER_ROCKONG_CHANNEL]))
                    A->rc_mode = SPIN_NORMAL_MODE;
            }
            else
            {
                A->rc_mode = TURN_AROUND_MODE;
            }
        }
        else if (switch_is_up(A->rc_data->rc.s[RIGHT_CHANNEL])) // wheel leg mode
        {
            static uint8_t spin_mode = 0;
            if (((A->test_flag.left_balance_init == 1) && (A->test_flag.right_balance_init == 1)) || (A->test_flag.upstair == 1))
            {

                // if ((A->rc_data->rc.ch[ROLLER_ROCKONG_CHANNEL] < -600) &&
                //     (A->leg_wheel_caculate.leg_wheel_state.acc_x_bf < -0.2f) &&
                //     (A->leg_wheel_caculate.leg_wheel_state.v_kf > 0.1f) &&
                //     (A->leg_wheel_caculate.leg_wheel_state.vx_set > 0.5f) &&
                //     (A->sensor_state.tof_distance[0] < 0.162f))
                // {
                //     A->test_flag.upstair = 1;
                // }
                if (A->test_flag.upstair == 0)
                {
                    if ((spin_mode == 1) && (fabs(A->sensor_state.ins_gyro[YAW_ADDR]) < 0.3f))
                    {
                        spin_mode = 0;
                    }

                    if (spin_mode == 0)
                    {
                        A->rc_mode = WHEEL_LEG_MODE;
                    }
                    else
                    {
                        A->rc_mode = WHEEL_NORMAL_MODE;
                    }

                    if (roller_is_down(A->rc_data->rc.ch[ROLLER_ROCKONG_CHANNEL]))
                    {
                        A->rc_mode = SPIN_NORMAL_MODE;
                        spin_mode = 1;
                    }
                }
                else
                {
                    A->rc_mode = CROSSING_UPSTAIR_LEG_MODE;
                }
            }
            else
            {
                A->rc_mode = WHEEL_NORMAL_MODE;
                if (roller_is_down(A->rc_data->rc.ch[ROLLER_ROCKONG_CHANNEL]))
                {
                    A->rc_mode = SPIN_NORMAL_MODE;
                    spin_mode = 1;
                }
            }
        }
        else
        {
            A->rc_mode = NO_CURRENT_MODE;
        }

        if (last_rc_mode == NO_CURRENT_MODE && A->rc_mode != NO_CURRENT_MODE)
        {
            last_rc_mode = A->rc_mode;
            A->rc_mode = NO_CURRENT_MODE;
        }
        else
        {
            last_rc_mode = A->rc_mode;
        }
    }

    /*UPDATE THE CONTROL MODE*/
    static uint8_t rc_mode_last = 0xff;
    switch (A->rc_mode)
    {
        /*no current*/
    case NO_CURRENT_MODE:
        // if (rc_mode_last != A->rc_mode)
        // {
        dm_motor_state->motor_para_enable = 0;
        clear_legwheelmode_para();
        clear_mergemode_para();
        clear_mergemode_ramp_para();
        // }
        break;
        /*four wheel normal car*/
    case WHEEL_NORMAL_MODE:
        if (rc_mode_last != A->rc_mode)
        {
            if (rc_mode_last == WHEEL_LEG_MODE)
            {
                A->helm_omni_state.init_speed = 0.8f;
            }
            else
            {
                A->helm_omni_state.init_speed = 1.8f;
            }
            dm_motor_state->motor_para_enable = 1;
            A->helm_omni_state.chassis_angle_set = A->sensor_state.ins_angle[ANGLE_Z_ADDR];
            clear_legwheelmode_para();
            clear_mergemode_para();
            clear_mergemode_ramp_para();
        }
        break;
        /*spin mode normal car*/
    case SPIN_NORMAL_MODE:
        if (rc_mode_last != A->rc_mode)
        {
            if (rc_mode_last == WHEEL_LEG_MODE)
            {
                A->helm_omni_state.init_speed = 0.5f;
            }
            else
            {
                A->helm_omni_state.init_speed = 1.8f;
            }
            dm_motor_state->motor_para_enable = 1;
            A->helm_omni_state.chassis_angle_set = A->sensor_state.ins_angle[ANGLE_Z_ADDR];
            clear_mergemode_para();
            clear_legwheelmode_para();
            clear_mergemode_ramp_para();
        }
        break;
        /*wheel leg mode*/
    case WHEEL_LEG_MODE:
    case CROSSING_UPSTAIR_LEG_MODE:
        if (rc_mode_last != A->rc_mode)
        {
            dm_motor_state->motor_para_enable = 1;
            A->leg_wheel_caculate.leg_wheel_state.chassis_angle_set = A->sensor_state.ins_angle[ANGLE_Z_ADDR];
            if (A->rc_mode != CROSSING_UPSTAIR_LEG_MODE)
            {
                A->helm_omni_state.init_speed = 0.8f;
            }
            else
            {
                A->leg_wheel_caculate.joint1_ok[0] = 0;
                A->leg_wheel_caculate.joint1_ok[1] = 0;
                A->leg_wheel_caculate.joint2_ok[0] = 0;
                A->leg_wheel_caculate.joint2_ok[1] = 0;
                A->leg_wheel_caculate.crossing_upstair_process = UPSTAIR_INIT;
                A->helm_omni_state.init_speed = 3.0f;
            }
            clear_mergemode_para();
            clear_legwheelmode_para();
            clear_mergemode_ramp_para();
            A->leg_wheel_caculate.leg_vertical_v_pid[0].out = 0;
            A->leg_wheel_caculate.leg_vertical_v_pid[0].out = 0;
            TD_init(&filter_user.leg_height_set_td, LEG_TD_R, 2, 0.001f, 0.2f);
        }
        break;
        /*wheel leg spin mode*/
    case SPIN_LEG_MODE:
        if (rc_mode_last != A->rc_mode)
        {
            dm_motor_state->motor_para_enable = 1;
            A->leg_wheel_caculate.leg_wheel_state.chassis_angle_set = A->sensor_state.ins_angle[ANGLE_Z_ADDR];
            clear_mergemode_para();
        }
        break;
        /*wheel leg upstair*/
    case UPSTAIR_LEG_MODE:
        if (rc_mode_last != A->rc_mode)
        {
            A->helm_omni_state.upstair_time = 0.0f;
            dm_motor_state->motor_para_enable = 1;
            clear_mergemode_para();
            clear_legwheelmode_para();
        }
        break;
        /*lift off mode*/
    case LIFT_LEG_MODE:
        if (rc_mode_last != A->rc_mode)
        {
            dm_motor_state->motor_para_enable = 1;
        }
        break;
    case TURN_AROUND_MODE:
        if (rc_mode_last != A->rc_mode)
        {
            dm_motor_state->motor_para_enable = 1;
            clear_mergemode_para();
            clear_legwheelmode_para();
        }
        break;
    default:
        break;
    }
    rc_mode_last = A->rc_mode;
}

void acv_control_set(assemble_chassis_t *A)
{
    if (A->debug_mode == 0)
    {

        switch (A->rc_mode)
        {
        case NO_CURRENT_MODE:
            if (A->rc_data->rc.ch[ROLLER_ROCKONG_CHANNEL] > 650)
            {
                A->test_flag.restart_cali_motor = 1;
            }
            break;
        case WHEEL_NORMAL_MODE:

            if (A->rc_data->rc.ch[RIGHT_ROCKONG_FORWARD] * ROCKONG_REUCTION > 0.1f)
            {
                if (A->helm_omni_state.vx_rp.out < -0.1f)
                {
                    A->helm_omni_state.vx_rp.out *= 0.97f;
                }
                A->helm_omni_state.vx_set = ramp_calc(&A->helm_omni_state.vx_rp,
                                                      5.0f * power_data.Ratio);
            }
            else if (A->rc_data->rc.ch[RIGHT_ROCKONG_FORWARD] * ROCKONG_REUCTION < -0.1f)
            {
                if (A->helm_omni_state.vx_rp.out > 0.1f)
                {
                    A->helm_omni_state.vx_rp.out *= 0.97f;
                }
                A->helm_omni_state.vx_set = ramp_calc(&A->helm_omni_state.vx_rp,
                                                      -5.0f * power_data.Ratio);
            }
            else
            {
                if (A->helm_omni_state.vx_rp.out > 0.1f)
                {
                    ramp_calc(&A->helm_omni_state.vx_rp, -18.0f);
                }
                else if (A->helm_omni_state.vx_rp.out < -0.1f)
                {
                    ramp_calc(&A->helm_omni_state.vx_rp, 18.0f);
                }
                else
                {
                    A->helm_omni_state.vx_rp.out = 0;
                }

                A->helm_omni_state.vx_set = A->helm_omni_state.vx_rp.out;
            }

            if (A->rc_data->rc.ch[RIGHT_ROCKONG_PARALLEL] * ROCKONG_REUCTION > 0.1f)
            {
                if (A->helm_omni_state.vy_rp.out < -0.1f)
                {
                    A->helm_omni_state.vy_rp.out *= 0.97f;
                }
                A->helm_omni_state.vy_set = ramp_calc(&A->helm_omni_state.vy_rp,
                                                      6.0f * power_data.Ratio);
            }
            else if (A->rc_data->rc.ch[RIGHT_ROCKONG_PARALLEL] * ROCKONG_REUCTION < -0.1f)
            {
                if (A->helm_omni_state.vy_rp.out > 0.1f)
                {
                    A->helm_omni_state.vy_rp.out *= 0.97f;
                }
                A->helm_omni_state.vy_set = ramp_calc(&A->helm_omni_state.vy_rp,
                                                      -6.0f * power_data.Ratio);
            }
            else
            {
                if (A->helm_omni_state.vy_rp.out > 0.1f)
                {
                    ramp_calc(&A->helm_omni_state.vy_rp, -19.0f);
                }
                else if (A->helm_omni_state.vy_rp.out < -0.1f)
                {
                    ramp_calc(&A->helm_omni_state.vy_rp, 19.0f);
                }
                else
                {
                    A->helm_omni_state.vy_rp.out = 0;
                }

                A->helm_omni_state.vy_set = A->helm_omni_state.vy_rp.out;
            }
            VAL_LIMIT(A->helm_omni_state.vx_set, -4.0f * power_data.Ratio, 4.0f * power_data.Ratio);
            VAL_LIMIT(A->helm_omni_state.vy_set, -3.0f * power_data.Ratio, 3.0f * power_data.Ratio);

            A->chassis_follow_pid[0].Kd = 140.0f;
            A->chassis_follow_v_pid[0].Kp = 1.0f;
            A->chassis_follow_v_pid[0].max_out = 10.3f;
            A->helm_omni_state.chassis_angle = -motor_ecd_to_angle_change((float)dj_motor_state[2].dji_motor_feedback.ecd, A->chassis_config.chassis_para_config[0].yaw_ecd);
            // A->helm_omni_state.chassis_angle_set -= A->rc_data->rc.ch[LEFT_ROCKONG_PARALLEL] * ROCKONG_REUCTION * dwt_period_main;
            // A->helm_omni_state.chassis_angle_set = rad_format(A->helm_omni_state.chassis_angle_set);

            if (fabs(A->helm_omni_state.chassis_angle) < 0.2f)
            {
                A->chassis_follow_pid[0].Iout = 0;
            }

            // A->helm_omni_state.w_set = -circle_PID_calc(&A->chassis_follow_pid[0], A->sensor_state.ins_angle[ANGLE_Z_ADDR], A->helm_omni_state.chassis_angle_set) * 2.0f;
            A->helm_omni_state.w_set = -circle_PID_calc(&A->chassis_follow_pid[0], A->helm_omni_state.chassis_angle, 0) * 4.5f;
            A->helm_omni_state.w_set = -PID_calc(&A->chassis_follow_v_pid[0], A->leg_wheel_caculate.leg_wheel_state.yaw_v_bw, -A->helm_omni_state.w_set);

            if (fabs(A->helm_omni_state.w_set) > 0.4f)
            {
                A->helm_omni_state.vx_set *= 0.4f + 0.6f * (A->chassis_follow_v_pid[0].max_out - fabs(A->helm_omni_state.w_set)) / (A->chassis_follow_v_pid[0].max_out - 0.4f);
                A->helm_omni_state.vy_set *= 0.4f + 0.6f * (A->chassis_follow_v_pid[0].max_out - fabs(A->helm_omni_state.w_set)) / (A->chassis_follow_v_pid[0].max_out - 0.4f);
            }
            __asm__("nop");
            break;
        case SPIN_NORMAL_MODE:
            float sin_yaw = arm_sin_f32(-A->helm_omni_state.chassis_angle);
            float cos_yaw = arm_cos_f32(-A->helm_omni_state.chassis_angle);
            float vx_set_raw = A->rc_data->rc.ch[RIGHT_ROCKONG_FORWARD] * ROCKONG_REUCTION * power_data.Ratio;
            float vy_set_raw = A->rc_data->rc.ch[RIGHT_ROCKONG_PARALLEL] * ROCKONG_REUCTION * power_data.Ratio;
            A->helm_omni_state.vx_set = cos_yaw * vx_set_raw + sin_yaw * vy_set_raw;
            A->helm_omni_state.vy_set = -sin_yaw * vx_set_raw + cos_yaw * vy_set_raw;
            A->chassis_follow_pid[0].Kd = 0.1f;
            A->chassis_follow_v_pid[0].Kp = 1.3f;
            A->chassis_follow_v_pid[0].max_out = 7.0f;
            A->helm_omni_state.chassis_angle_set -= A->rc_data->rc.ch[LEFT_ROCKONG_PARALLEL] * ROCKONG_REUCTION * dwt_period_main;
            A->helm_omni_state.chassis_angle_set = rad_format(A->helm_omni_state.chassis_angle_set);
            A->helm_omni_state.w_set = -PID_calc(&A->chassis_follow_v_pid[0], A->sensor_state.ins_gyro[YAW_ADDR], 9.0f * power_data.Ratio);

            break;
        case WHEEL_LEG_MODE:

            if (A->rc_data->rc.ch[ROLLER_ROCKONG_CHANNEL] < 0)
                A->leg_wheel_caculate.leg_wheel_state.leg_height_set[0] = A->chassis_config.chassis_para_config->chassis_offset_height - A->rc_data->rc.ch[ROLLER_ROCKONG_CHANNEL] * ROLLER_REUCTION * 1.45f;
            else
                A->leg_wheel_caculate.leg_wheel_state.leg_height_set[0] = A->chassis_config.chassis_para_config->chassis_offset_height;
            A->leg_wheel_caculate.leg_wheel_state.leg_height_set[0] = TD_calc(&filter_user.leg_height_set_td, A->leg_wheel_caculate.leg_wheel_state.leg_height_set[0]);
            A->leg_wheel_caculate.leg_wheel_state.leg_height_set[1] = A->leg_wheel_caculate.leg_wheel_state.leg_height_set[0];
            if (A->rc_data->rc.ch[RIGHT_ROCKONG_FORWARD] * ROCKONG_REUCTION > 0.1f)
            {
                if (A->leg_wheel_caculate.vx_rp.out < -0.1f)
                {
                    A->leg_wheel_caculate.vx_rp.out *= 0.97f;
                }
                A->leg_wheel_caculate.leg_wheel_state.vx_set = ramp_calc(&A->leg_wheel_caculate.vx_rp,
                                                                         8.0f - (A->leg_wheel_caculate.leg_wheel_state.leg_height_set[0] - A->chassis_config.chassis_para_config->chassis_offset_height) * 50);
            }
            else if (A->rc_data->rc.ch[RIGHT_ROCKONG_FORWARD] * ROCKONG_REUCTION < -0.1f)
            {
                if (A->leg_wheel_caculate.vx_rp.out > 0.1f)
                {
                    A->leg_wheel_caculate.vx_rp.out *= 0.97f;
                }
                A->leg_wheel_caculate.leg_wheel_state.vx_set = ramp_calc(&A->leg_wheel_caculate.vx_rp,
                                                                         -8.0f + (A->leg_wheel_caculate.leg_wheel_state.leg_height_set[0] - A->chassis_config.chassis_para_config->chassis_offset_height) * 50);
            }
            else
            {
                if (A->leg_wheel_caculate.vx_rp.out > 0.1f)
                {
                    ramp_calc(&A->leg_wheel_caculate.vx_rp, -17.0f);
                }
                else if (A->leg_wheel_caculate.vx_rp.out < -0.1f)
                {
                    ramp_calc(&A->leg_wheel_caculate.vx_rp, 17.0f);
                }
                else
                {
                    A->leg_wheel_caculate.vx_rp.out = 0;
                }

                A->leg_wheel_caculate.leg_wheel_state.vx_set = A->leg_wheel_caculate.vx_rp.out;
            }
            VAL_LIMIT(A->leg_wheel_caculate.leg_wheel_state.vx_set,
                      -4.0f + (A->leg_wheel_caculate.leg_wheel_state.leg_height_set[0] - A->chassis_config.chassis_para_config->chassis_offset_height) * 4,
                      4.0f - (A->leg_wheel_caculate.leg_wheel_state.leg_height_set[0] - A->chassis_config.chassis_para_config->chassis_offset_height) * 4);
            A->leg_wheel_caculate.leg_wheel_state.vy_set = A->rc_data->rc.ch[RIGHT_ROCKONG_PARALLEL] * ROCKONG_REUCTION;
            A->leg_wheel_caculate.leg_wheel_state.chassis_angle_set -= A->rc_data->rc.ch[LEFT_ROCKONG_PARALLEL] * ROCKONG_REUCTION * dwt_period_main / 1.4f;
            A->leg_wheel_caculate.leg_wheel_state.chassis_angle_set = rad_format(A->leg_wheel_caculate.leg_wheel_state.chassis_angle_set);
            A->chassis_follow_pid[0].Kd = 300.0f;
            A->chassis_follow_v_pid[0].Kp = 1.2f;
            A->chassis_follow_v_pid[0].max_out = 6.3f;
            A->leg_wheel_caculate.leg_wheel_state.chassis_angle = -motor_ecd_to_angle_change((float)dj_motor_state[2].dji_motor_feedback.ecd, A->chassis_config.chassis_para_config[0].yaw_ecd);
            // A->leg_wheel_caculate.leg_wheel_state.w_set = -circle_PID_calc(&A->chassis_follow_pid[0], A->sensor_state.ins_angle[ANGLE_Z_ADDR], A->leg_wheel_caculate.leg_wheel_state.chassis_angle_set);
            A->leg_wheel_caculate.leg_wheel_state.w_set = -circle_PID_calc(&A->chassis_follow_pid[0], A->leg_wheel_caculate.leg_wheel_state.chassis_angle, 0) * 2.5f;
            A->leg_wheel_caculate.leg_wheel_state.w_set = -PID_calc(&A->chassis_follow_v_pid[0], A->leg_wheel_caculate.leg_wheel_state.yaw_v_bw, -A->leg_wheel_caculate.leg_wheel_state.w_set);
            if (fabs(A->leg_wheel_caculate.leg_wheel_state.w_set) > 0.4f)
            {
                A->leg_wheel_caculate.leg_wheel_state.vx_set *= 0.5f + 0.5f * (A->chassis_follow_v_pid[0].max_out - fabs(A->leg_wheel_caculate.leg_wheel_state.w_set)) / (A->chassis_follow_v_pid[0].max_out - 0.4f);
                A->leg_wheel_caculate.leg_wheel_state.vy_set *= 0.5f + 0.5f * (A->chassis_follow_v_pid[0].max_out - fabs(A->leg_wheel_caculate.leg_wheel_state.w_set)) / (A->chassis_follow_v_pid[0].max_out - 0.4f);
            }
            if (A->hardware_set.power_buffer < 25)
            {
                A->leg_wheel_caculate.leg_wheel_state.w_set = 0;
            }

            break;
        case SPIN_LEG_MODE:
            A->leg_wheel_caculate.leg_wheel_state.vx_set = A->rc_data->rc.ch[RIGHT_ROCKONG_FORWARD] * ROCKONG_REUCTION / 1.1f;
            A->leg_wheel_caculate.leg_wheel_state.vy_set = A->rc_data->rc.ch[RIGHT_ROCKONG_PARALLEL] * ROCKONG_REUCTION / 1.1f;
            A->leg_wheel_caculate.leg_wheel_state.w_set = 2.0f;
            break;
        case UPSTAIR_LEG_MODE:
        case CROSSING_UPSTAIR_LEG_MODE:
            A->helm_omni_state.vx_set = 0;
            A->helm_omni_state.vy_set = 0;
            A->leg_wheel_caculate.leg_wheel_state.vx_set = 0;
            A->leg_wheel_caculate.leg_wheel_state.vy_set = 0;
            A->leg_wheel_caculate.leg_wheel_state.w_set = 0;
            break;

        case LIFT_LEG_MODE:

            break;
        default:

            break;
        }
    }
}

void HardFault_Handler_C(uint32_t *stack_frame)
{
    // // 提取关键寄存器
    // uint32_t r0 = stack_frame[0];
    // uint32_t r1 = stack_frame[1];
    // uint32_t r2 = stack_frame[2];
    // uint32_t r3 = stack_frame[3];
    // uint32_t r12 = stack_frame[4];
    // uint32_t lr = stack_frame[5];  // Link Register (LR)
    // uint32_t pc = stack_frame[6];  // Program Counter (PC)
    // uint32_t psr = stack_frame[7]; // Program Status Register (xPSR)
    // // 打印信息（需提前初始化串口）
    // LOG_INFO("*****HardFault Occurred!*****\n");
    // char buffer[64];
    // snprintf(buffer, sizeof(buffer), "R0  = 0x%08lx\n", r0);
    // LOG_INFO(buffer);
    // snprintf(buffer, sizeof(buffer), "R1  = 0x%08lx\n", r1);
    // LOG_INFO(buffer);
    // snprintf(buffer, sizeof(buffer), "R2  = 0x%08lx\n", r2);
    // LOG_INFO(buffer);
    // snprintf(buffer, sizeof(buffer), "R3  = 0x%08lx\n", r3);
    // LOG_INFO(buffer);
    // snprintf(buffer, sizeof(buffer), "R12 = 0x%08lx\n", r12);
    // LOG_INFO(buffer);
    // snprintf(buffer, sizeof(buffer), "LR  = 0x%08lx\n", lr);
    // LOG_INFO(buffer);
    // snprintf(buffer, sizeof(buffer), "PC  = 0x%08lx\n", pc);
    // LOG_INFO(buffer);
    // snprintf(buffer, sizeof(buffer), "PSR = 0x%08lx\n", psr);
    // LOG_INFO(buffer);

    // // 可选：分析故障原因（如BFAR、CFSR等）
    // uint32_t cfsr = SCB->CFSR;
    // uint32_t hfsr = SCB->HFSR;
    // uint32_t bfar = SCB->BFAR;
    // snprintf(buffer, sizeof(buffer), "CFSR = 0x%08lx\n", cfsr);
    // LOG_INFO(buffer);
    // snprintf(buffer, sizeof(buffer), "HFSR = 0x%08lx\n", hfsr);
    // LOG_INFO(buffer);
    // snprintf(buffer, sizeof(buffer), "BFAR = 0x%08lx\n", bfar);
    // LOG_INFO(buffer);

    // // 解析错误类型
    // LOG_INFO("--- Fault Analysis ---\n");
    // // 1. 检查HFSR.FORCED（强制升级的异常）
    // if (hfsr & SCB_HFSR_FORCED_Msk)
    // {
    //     LOG_INFO("[HFSR] Fault escalated to HardFault.\n");

    //     // 检查具体来源
    //     if (cfsr & 0xFFFF0000)
    //     { // 用法错误触发
    //         LOG_INFO("  Source: Usage Fault.\n");
    //     }
    //     if (cfsr & 0xFF00)
    //     { // 总线错误触发
    //         LOG_INFO("  Source: Bus Fault.\n");
    //     }
    //     if (cfsr & 0xFF)
    //     { // 内存管理错误触发
    //         LOG_INFO("  Source: MemManage Fault.\n");
    //     }
    // }

    // // 2. 解析CFSR
    // if (cfsr & 0xFFFF0000)
    // { // 用法错误
    //     LOG_INFO("[Usage Fault]\n");
    //     if (cfsr & (1 << 0))
    //         LOG_INFO("  DIVBYZERO: Divide by zero.\n");
    //     if (cfsr & (1 << 1))
    //         LOG_INFO("  UNALIGNED: Unaligned access.\n");
    //     if (cfsr & (1 << 3))
    //         LOG_INFO("  NOCP: Coprocessor access error.\n");
    //     if (cfsr & (1 << 8))
    //         LOG_INFO("  INVPC: Invalid PC on exception return.\n");
    //     if (cfsr & (1 << 9))
    //         LOG_INFO("  INVSTATE: Invalid execution state.\n");
    // }
    // if (cfsr & 0xFF00)
    // { // 总线错误
    //     LOG_INFO("[Bus Fault]\n");
    //     if (cfsr & (1 << 8))
    //         LOG_INFO("  IBUSERR: Instruction fetch error.\n");
    //     if (cfsr & (1 << 9))
    //         LOG_INFO("  PRECISERR: Precise data access error (see BFAR).\n");
    //     if (cfsr & (1 << 10))
    //         LOG_INFO("  IMPRECISERR: Imprecise data access error.\n");
    //     if (cfsr & (1 << 11))
    //         LOG_INFO("  UNSTKERR: Bus fault on exception return.\n");
    //     if (cfsr & (1 << 12))
    //         LOG_INFO("  STKERR: Bus fault on exception entry.\n");
    // }
    // if (cfsr & 0xFF)
    // { // 内存管理错误
    //     LOG_INFO("[MemManage Fault]\n");
    //     if (cfsr & (1 << 0))
    //         LOG_INFO("  IACCVIOL: Instruction access violation.\n");
    //     if (cfsr & (1 << 1))
    //         LOG_INFO("  DACCVIOL: Data access violation.\n");
    //     if (cfsr & (1 << 3))
    //         LOG_INFO("  MUNSTKERR: MemManage fault on exception return.\n");
    //     if (cfsr & (1 << 4))
    //         LOG_INFO("  MSTKERR: MemManage fault on exception entry.\n");
    //     if (cfsr & (1 << 7))
    //         LOG_INFO("  MMARVALID: MMFAR is valid.\n");
    // }

    // // 3. 其他HFSR标志
    // if (hfsr & SCB_HFSR_VECTTBL_Msk)
    // {
    //     LOG_INFO("[HFSR] Vector table read error.\n");
    // }
    // if (hfsr & SCB_HFSR_DEBUGEVT_Msk)
    // {
    //     LOG_INFO("[HFSR] Debug event triggered HardFault.\n");
    // }
}
static fp32 motor_ecd_to_angle_change(uint16_t ecd, const uint16_t offset_ecd)
{
    int32_t relative_ecd = ecd - offset_ecd;
    if (relative_ecd > HALF_ECD_RANGE)
    {
        relative_ecd -= ECD_RANGE;
    }
    else if (relative_ecd < -HALF_ECD_RANGE)
    {
        relative_ecd += ECD_RANGE;
    }

    return relative_ecd * MOTOR_ECD_TO_RAD;
}