/*
total logic code there
*/

#include "main_task.h"
#include "cmsis_os.h"
#include "para_config.h"
#include "tof_sense.h"
assemble_chassis_t acv =
    {
        .rc_mode = MODE1,
        .chassis_mode = CHASSIS_NONE,
        .leg_mode = LEG_NONE,
        .chassis_config.joint_config = {JOINT_LEFT1, JOINT_LEFT2, JOINT_RIGHT1, JOINT_RIGHT2},
        .chassis_config.helm_config = {HELM_LEFT1, HELM_RIGHT1},
        .chassis_config.wheel_config = {WHEEL_LEFT1, WHEEL_RIGHT1},
        .chassis_config.chassis_para_config = {CHASSIS_PARA_CONFIG},
        .chassis_config.pid_config.helm_pid_config = {HELM_LEFT1_PID, HELM_RIGHT1_PID},
        .chassis_config.pid_config.wheel_pid_config = {WHEEL_LEFT1_PID, WHEEL_RIGHT1_PID},
        .leg_wheel_caculate.lqr_para = {LQR_PARA_CONFIG},
        .leg_wheel_caculate.leg_vertical_pid = {LEG_VERTICAL_PID},
        .leg_wheel_caculate.leg_roll_pid = {LEG_ROLL_PID},
        .helm_omni_state.wheel_speed_pid = {LEFT_WHEEL_PID, RIGHT_WHEEL_PID},
        .chassis_follow_pid = {CHASSIS_FOLLOW_PID},
};

void main_task(void const *argument)
{

    control_init(&acv);
    while (acv.init_state.device_online.rc_online == 0)
    {
        vTaskDelay(1);
    };

    uint32_t system_clock = osKernelSysTick();
    while (1)
    {
        taskENTER_CRITICAL();
        /*account to */
        rc_mode_update(&acv);
        acv_control_set(&acv);

        taskEXIT_CRITICAL();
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
void rc_mode_update(assemble_chassis_t *A)
{

    if (A->debug_mode == 0)
    {
        if (switch_is_down(A->rc_data->rc.s[RIGHT_CHANNEL])) // no current mode
        {
            A->rc_mode = MODE1;
        }
        else if (switch_is_mid(A->rc_data->rc.s[RIGHT_CHANNEL])) // four wheel normal car
        {
            A->rc_mode = MODE2;
            if (roller_is_down(A->rc_data->rc.ch[ROLLER_ROCKONG_CHANNEL]))
                A->rc_mode = MODE3;
        }
        else if (switch_is_up(A->rc_data->rc.s[RIGHT_CHANNEL])) // wheel leg mode
        {
            A->rc_mode = MODE4;
        }
        else
        {
            A->rc_mode = MODE1;
        }
    }

    /*UPDATE THE CONTROL MODE*/
    static uint8_t rc_mode_last = MODE1;
    switch (A->rc_mode)
    {
        /*no current*/
    case MODE1:
        A->chassis_mode = CHASSIS_NONE;
        A->chassis_mode = LEG_NONE;
        if (rc_mode_last != A->rc_mode)
        {
            dm_motor_state->motor_para_enable = 0;
        }
        break;
        /*four wheel normal car*/
    case MODE2:
        A->chassis_mode = CHASSIS_NORM;
        A->chassis_mode = LEG_POSITION;
        if (rc_mode_last != A->rc_mode)
        {
            dm_motor_state->motor_para_enable = 1;
        }
        break;
        /*spin mode normal car*/
    case MODE3:
        A->chassis_mode = CHASSIS_SPIN;
        A->chassis_mode = LEG_POSITION;
        if (rc_mode_last != A->rc_mode)
        {
            dm_motor_state->motor_para_enable = 1;
        }
        break;
        /*wheel leg mode*/
    case MODE4:
        A->chassis_mode = CHASSIS_WHEEL_LEG;
        A->chassis_mode = LEG_NORM;
        if (rc_mode_last != A->rc_mode)
        {
            dm_motor_state->motor_para_enable = 1;
        }
        break;
        /*wheel leg spin mode*/
    case MODE5:
        A->chassis_mode = CHASSIS_WHEEL_LEG_SPIN;
        A->chassis_mode = LEG_NORM;
        if (rc_mode_last != A->rc_mode)
        {
            dm_motor_state->motor_para_enable = 1;
        }
        break;
        /*wheel leg upstair*/
    case MODE6:
        A->chassis_mode = CHASSIS_NORM;
        A->chassis_mode = LEG_NORM_UP;
        if (rc_mode_last != A->rc_mode)
        {
            dm_motor_state->motor_para_enable = 1;
        }
        break;
        /*lift off mode*/
    case MODE7:
        A->chassis_mode = CHASSIS_NONE;
        A->chassis_mode = LEG_OFF;
        if (rc_mode_last != A->rc_mode)
        {
            dm_motor_state->motor_para_enable = 1;
        }
        break;
    default:
        A->chassis_mode = CHASSIS_NONE;
        A->chassis_mode = LEG_NONE;
        break;
    }
    rc_mode_last = A->rc_mode;
}

void acv_control_set(assemble_chassis_t *A)
{
    if (A->debug_mode == 0)
    {

        switch (A->chassis_mode)
        {
        case CHASSIS_NONE:

            break;
        case CHASSIS_NORM:
            A->helm_omni_state.vx_set = A->rc_data->rc.ch[RIGHT_ROCKONG_FORWARD] * ROCKONG_REUCTION;
            A->helm_omni_state.vy_set = A->rc_data->rc.ch[RIGHT_ROCKONG_PARALLEL] * ROCKONG_REUCTION;
            A->helm_omni_state.w_set = PID_calc(&A->chassis_follow_pid[0], A->helm_omni_state.chassis_angle, 0);

        case CHASSIS_SPIN:
            A->helm_omni_state.vx_set = A->rc_data->rc.ch[RIGHT_ROCKONG_FORWARD] * ROCKONG_REUCTION;
            A->helm_omni_state.vy_set = A->rc_data->rc.ch[RIGHT_ROCKONG_PARALLEL] * ROCKONG_REUCTION;
            A->helm_omni_state.w_set = 2.0f;
            break;
            break;
        case CHASSIS_WHEEL_LEG:
            A->leg_wheel_caculate.leg_wheel_state.vx_set = A->rc_data->rc.ch[RIGHT_ROCKONG_FORWARD] * ROCKONG_REUCTION;
            A->leg_wheel_caculate.leg_wheel_state.vy_set = A->rc_data->rc.ch[RIGHT_ROCKONG_PARALLEL] * ROCKONG_REUCTION;
            A->leg_wheel_caculate.leg_wheel_state.w_set = PID_calc(&A->chassis_follow_pid[0], A->leg_wheel_caculate.leg_wheel_state.chassis_angle, 0);
            break;
        case CHASSIS_WHEEL_LEG_SPIN:
            A->leg_wheel_caculate.leg_wheel_state.vx_set = A->rc_data->rc.ch[RIGHT_ROCKONG_FORWARD] * ROCKONG_REUCTION;
            A->leg_wheel_caculate.leg_wheel_state.vy_set = A->rc_data->rc.ch[RIGHT_ROCKONG_PARALLEL] * ROCKONG_REUCTION;
            A->leg_wheel_caculate.leg_wheel_state.w_set = 2.0f;
            break;
        case CHASSIS_STOP:
            A->helm_omni_state.vx_set = 0;
            A->helm_omni_state.vy_set = 0;
            A->leg_wheel_caculate.leg_wheel_state.vx_set = 0;
            A->leg_wheel_caculate.leg_wheel_state.vy_set = 0;
            break;

        case CHASSIS_TEST:

            break;
        default:

            break;
        }
    }
}
