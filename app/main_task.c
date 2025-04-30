/*
total logic code there
*/

#include "main_task.h"
#include "cmsis_os.h"
#include "para_config.h"
#include "tof_sense.h"
#include "buzzer_detect.h"
#include "bsp_dwt.h"
#include "power_control.h"
assemble_chassis_t acv =
    {
        .rc_mode = NO_CURRENT_MODE,
        .chassis_config.joint_config = {JOINT_LEFT1, JOINT_LEFT2, JOINT_RIGHT1, JOINT_RIGHT2},
        .chassis_config.helm_config = {HELM_LEFT1, HELM_RIGHT1},
        .chassis_config.wheel_config = {WHEEL_LEFT1, WHEEL_RIGHT1},
        .chassis_config.chassis_para_config = {CHASSIS_PARA_CONFIG},
        .leg_wheel_caculate.lqr_para = {LQR_PARA_CONFIG},
        .leg_wheel_caculate.leg_vertical_pid = {LEFT_LEG_VERTICAL_PID, RIGHT_LEG_VERTICAL_PID},
        .leg_wheel_caculate.leg_roll_pid = {LEG_ROLL_PID},
        .leg_wheel_caculate.leg_wheel_state.leg_height_set = {0.15f, 0.15f},
        .helm_omni_state.wheel_speed_pid = {LEFT_WHEEL_PID, RIGHT_WHEEL_PID},
        .helm_omni_state.helm_angle_pid = {LEFT_HELM_PID, RIGHT_HELM_PID},
        .chassis_follow_pid = {CHASSIS_FOLLOW_PID},
        .leg_wheel_caculate.leg_consistant_pid = {LEG_CONSISTANT_PID},
        .test_flag.no_lift_test = 0,
        .test_flag.no_gimbal_mode = 1,
};
uint32_t dwt_count_main;
float dwt_period_main;

fp32 dwt_code_main = 0;
static uint32_t dwt_code_count = 0;
void main_task(void const *argument)
{
    PRINT("into main_task~\n", 1);
    buzzer_detect_init();
    control_init(&acv);
    while (acv.init_state.device_online.rc_online == 0)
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
    A->rc_data = get_remote_control_point();
    A->sensor_state.ins_angle = get_angle_data_point();
    A->sensor_state.ins_gyro = get_gyro_data_point();
    A->sensor_state.ins_accl = get_accel_data_point();
    A->sensor_state.tof_distance = get_tof_distance_point(TOF_ID - 1);
}

void control_data_update(assemble_chassis_t *A)
{
}
void rc_mode_update(assemble_chassis_t *A)
{

    if (A->debug_mode == 0)
    {
        if (switch_is_down(A->rc_data->rc.s[RIGHT_CHANNEL])) // no current mode
        {
            A->rc_mode = NO_CURRENT_MODE;
        }
        else if (switch_is_mid(A->rc_data->rc.s[RIGHT_CHANNEL])) // four wheel normal car
        {
            if (A->rc_data->rc.ch[ROLLER_ROCKONG_CHANNEL] < -650)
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
            if (A->test_flag.turn_around == 0)
                A->rc_mode = WHEEL_LEG_MODE;
            else
                A->rc_mode = TURN_AROUND_MODE;
        }
        else
        {
            A->rc_mode = NO_CURRENT_MODE;
        }
    }

    /*UPDATE THE CONTROL MODE*/
    static uint8_t rc_mode_last = NO_CURRENT_MODE;
    switch (A->rc_mode)
    {
        /*no current*/
    case NO_CURRENT_MODE:
        if (rc_mode_last != A->rc_mode)
        {
            dm_motor_state->motor_para_enable = 0;
            clear_legwheelmode_para();
            clear_mergemode_ramp_para();
        }
        break;
        /*four wheel normal car*/
    case WHEEL_NORMAL_MODE:
        if (rc_mode_last != A->rc_mode)
        {
            dm_motor_state->motor_para_enable = 1;
            A->helm_omni_state.chassis_angle_set = A->sensor_state.ins_angle[ANGLE_Z_ADDR];
            clear_legwheelmode_para();
            clear_mergemode_ramp_para();
        }
        break;
        /*spin mode normal car*/
    case SPIN_NORMAL_MODE:
        if (rc_mode_last != A->rc_mode)
        {
            dm_motor_state->motor_para_enable = 1;
            A->helm_omni_state.chassis_angle_set = A->sensor_state.ins_angle[ANGLE_Z_ADDR];

            clear_legwheelmode_para();
            clear_mergemode_ramp_para();
        }
        break;
        /*wheel leg mode*/
    case WHEEL_LEG_MODE:
        if (rc_mode_last != A->rc_mode)
        {
            dm_motor_state->motor_para_enable = 1;
            A->leg_wheel_caculate.leg_wheel_state.chassis_angle_set = A->sensor_state.ins_angle[ANGLE_Z_ADDR];
            clear_mergemode_para();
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
            dm_motor_state->motor_para_enable = 1;
            clear_mergemode_para();
        }
        break;
        /*lift off mode*/
    case LIFT_LEG_MODE:
        if (rc_mode_last != A->rc_mode)
        {
            dm_motor_state->motor_para_enable = 1;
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
            A->helm_omni_state.vx_set = A->rc_data->rc.ch[RIGHT_ROCKONG_FORWARD] * ROCKONG_REUCTION * power_data.Ratio;
            A->helm_omni_state.vy_set = A->rc_data->rc.ch[RIGHT_ROCKONG_PARALLEL] * ROCKONG_REUCTION * power_data.Ratio;
            A->helm_omni_state.chassis_angle_set -= A->rc_data->rc.ch[LEFT_ROCKONG_PARALLEL] * ROCKONG_REUCTION * dwt_period_main;
            A->helm_omni_state.chassis_angle_set = rad_format(A->helm_omni_state.chassis_angle_set);
            if (fabs(A->helm_omni_state.chassis_angle) < 0.25f)
            {
                A->chassis_follow_pid[0].Iout = 0;
            }
            A->helm_omni_state.w_set = -circle_PID_calc(&A->chassis_follow_pid[0], A->sensor_state.ins_angle[ANGLE_Z_ADDR], A->helm_omni_state.chassis_angle_set);
            __asm__("nop");
            break;
        case SPIN_NORMAL_MODE:
            float sin_yaw = arm_sin_f32(-A->helm_omni_state.chassis_angle);
            float cos_yaw = arm_cos_f32(-A->helm_omni_state.chassis_angle);
            float vx_set_raw = A->rc_data->rc.ch[RIGHT_ROCKONG_FORWARD] * ROCKONG_REUCTION * power_data.Ratio;
            float vy_set_raw = A->rc_data->rc.ch[RIGHT_ROCKONG_PARALLEL] * ROCKONG_REUCTION * power_data.Ratio;
            A->helm_omni_state.vx_set = cos_yaw * vx_set_raw + sin_yaw * vy_set_raw;
            A->helm_omni_state.vy_set = -sin_yaw * vx_set_raw + cos_yaw * vy_set_raw;
            A->helm_omni_state.chassis_angle_set -= A->rc_data->rc.ch[LEFT_ROCKONG_PARALLEL] * ROCKONG_REUCTION * dwt_period_main;
            A->helm_omni_state.chassis_angle_set = rad_format(A->helm_omni_state.chassis_angle_set);
            A->helm_omni_state.w_set = 1.3f;

            break;
        case WHEEL_LEG_MODE:
            A->leg_wheel_caculate.leg_wheel_state.vx_set = A->rc_data->rc.ch[RIGHT_ROCKONG_FORWARD] * ROCKONG_REUCTION / 4;
            A->leg_wheel_caculate.leg_wheel_state.vy_set = A->rc_data->rc.ch[RIGHT_ROCKONG_PARALLEL] * ROCKONG_REUCTION / 4;
            A->leg_wheel_caculate.leg_wheel_state.chassis_angle_set -= A->rc_data->rc.ch[LEFT_ROCKONG_PARALLEL] * ROCKONG_REUCTION * dwt_period_main;
            A->leg_wheel_caculate.leg_wheel_state.chassis_angle_set = rad_format(A->leg_wheel_caculate.leg_wheel_state.chassis_angle_set);
            A->leg_wheel_caculate.leg_wheel_state.w_set = -circle_PID_calc(&A->chassis_follow_pid[0], A->sensor_state.ins_angle[ANGLE_Z_ADDR], A->leg_wheel_caculate.leg_wheel_state.chassis_angle_set);
            A->leg_wheel_caculate.leg_wheel_state.leg_height_set[0] = A->chassis_config.chassis_para_config->chassis_offset_height - A->rc_data->rc.ch[ROLLER_ROCKONG_CHANNEL] * ROLLER_REUCTION;
            A->leg_wheel_caculate.leg_wheel_state.leg_height_set[1] = A->chassis_config.chassis_para_config->chassis_offset_height - A->rc_data->rc.ch[ROLLER_ROCKONG_CHANNEL] * ROLLER_REUCTION;
            break;
        case SPIN_LEG_MODE:
            A->leg_wheel_caculate.leg_wheel_state.vx_set = A->rc_data->rc.ch[RIGHT_ROCKONG_FORWARD] * ROCKONG_REUCTION / 3;
            A->leg_wheel_caculate.leg_wheel_state.vy_set = A->rc_data->rc.ch[RIGHT_ROCKONG_PARALLEL] * ROCKONG_REUCTION / 3;
            A->leg_wheel_caculate.leg_wheel_state.w_set = 2.0f;
            break;
        case UPSTAIR_LEG_MODE:
            A->helm_omni_state.vx_set = 0;
            A->helm_omni_state.vy_set = 0;
            A->leg_wheel_caculate.leg_wheel_state.vx_set = 0;
            A->leg_wheel_caculate.leg_wheel_state.vy_set = 0;
            break;

        case LIFT_LEG_MODE:

            break;
        default:

            break;
        }
    }
}
