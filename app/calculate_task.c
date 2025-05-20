/*
calculate task code there
*/
#include "calculate_task.h"
#include "main_task.h"
#include "arm_math.h"
#include "math.h"
#include "dji_motor.h"
#include "dm_motor.h"
#include "bsp_dwt.h"
#include "user_lib.h"
#include "Average_Filter.h"
#include "observe_task.h"
#include "fdcan_task.h"
#include "referee.h"

#define INIT_THETA2 (180.0f - 44.07f) / 57.06f
uint32_t dwt_count;
float dwt_period_calculate;
fp32 dwt_code_calculate = 0;
static uint32_t dwt_code_calculate_count = 0;

filter_user_t filter_user;
leg_wheel_turn_around_t leg_wheel_turn_around;
extern QueueHandle_t print_queue;
extern QueueHandle_t log_queue;
void wheel_leg_upstair(assemble_chassis_t *A);
void wheel_leg_crossing_upstair(assemble_chassis_t *A);
void calculate_task(void const *argument)
{

    ADD_PRINT("into calculate_task~\n");
    while (acv.init_state.device_online.chassis_online == 0)
    {
        vTaskDelay(10);
    }
    clear_mergemode_ramp_para();
    Butter_worth_Filter_init(&filter_user.acc_x_bw, 5, 0.001);
    Butter_worth_Filter_init(&filter_user.theta3_dot_bw[0], 115, 0.001);
    Butter_worth_Filter_init(&filter_user.theta3_dot_bw[1], 115, 0.001);
    Butter_worth_Filter_init(&filter_user.pitch_v_bw, 120, 0.001);
    Butter_worth_Filter_init(&filter_user.yaw_v_bw, 20, 0.001);
    Butter_worth_Filter_init(&filter_user.leg_height_bw[0], 100, 0.001);
    Butter_worth_Filter_init(&filter_user.leg_height_bw[1], 100, 0.001);
    xvEstimateKF_Init(&vaEstimateKF);
    dwt_period_calculate = DWT_GetDeltaT(&dwt_count);
    vTaskDelay(1);
    while (acv.init_state.device_online.chassis_online == 0)
    {
        dwt_period_calculate = DWT_GetDeltaT(&dwt_count);
        vTaskDelay(1);
    };
    ADD_LOG("calculate_task finish init\n");
    // uint32_t system_clock_calculate = osKernelSysTick();
    while (1)
    {
        DWT_GetDeltaT(&dwt_code_calculate_count);
        dwt_period_calculate = DWT_GetDeltaT(&dwt_count);
        assemble_calculate_loop(&acv);

        // vTaskDelayUntil(&system_clock_calculate, 1);
        dwt_code_calculate = DWT_GetDeltaT(&dwt_code_calculate_count);
        vTaskDelay(1);
    }
}
void assemble_calculate_loop(assemble_chassis_t *A)
{
    switch (A->rc_mode)
    {
    case NO_CURRENT_MODE:
        break;
    case WHEEL_NORMAL_MODE:
    case SPIN_NORMAL_MODE:
        A->test_flag.leg_output = 0;
        A->test_flag.wheel_output = 0;
        wheel_leg_calculate(A);
        helm_omni_merge_calculate(A);
        break;
    case WHEEL_LEG_MODE:
    case SPIN_LEG_MODE:

        A->test_flag.leg_output = 1;
        A->test_flag.wheel_output = 1;
        wheel_leg_calculate(A);
        break;
    case CROSSING_UPSTAIR_LEG_MODE:
        A->test_flag.leg_output = 0;
        A->test_flag.wheel_output = 0;
        wheel_leg_crossing_upstair(A);
        wheel_leg_calculate(A);
        break;
    case UPSTAIR_LEG_MODE:
        A->test_flag.leg_output = 0;
        A->test_flag.wheel_output = 0;
        wheel_leg_upstair(A);
        wheel_leg_calculate(A);
        helm_omni_merge_calculate(A);

        break;
    case LIFT_LEG_MODE:
        A->test_flag.leg_output = 1;
        A->test_flag.wheel_output = 1;
        break;
    case TURN_AROUND_MODE:
        wheel_leg_turn_around();
        A->test_flag.wheel_output = 0;
        break;
    default:
        break;
    }
}
void wheel_leg_upstair(assemble_chassis_t *A)
{

    A->helm_omni_state.upstair_time += dwt_period_calculate;
    switch (A->helm_omni_state.upstair_process)
    {
    case UPSTAIR_INIT:
        if (A->helm_omni_state.upstair_time > 0.1f)
            A->helm_omni_state.upstair_process = UPSTAIR_UP;
        break;
    case UPSTAIR_UP:
        if (A->helm_omni_state.upstair_time > 0.179f)
            A->helm_omni_state.upstair_process = UPSTAIR_CONTRACT;
        break;
    case UPSTAIR_CONTRACT:
        if (A->helm_omni_state.upstair_time > 0.45f)
            A->helm_omni_state.upstair_process = UPSTAIR_OK;
        break;
    case UPSTAIR_OK:
        if (A->helm_omni_state.upstair_time > 0.85f)
        {
            A->test_flag.upstair = 0;
            A->helm_omni_state.upstair_time = 0;
            A->helm_omni_state.upstair_process = UPSTAIR_INIT;
        }
        break;
    default:

        break;
    }
}

void wheel_leg_crossing_upstair(assemble_chassis_t *A)
{

    switch (A->leg_wheel_caculate.crossing_upstair_process)
    {
    case UPSTAIR_INIT:
        A->leg_wheel_caculate.crossing_upstair_process = UPSTAIR_UP;
        break;
    case UPSTAIR_UP:

        break;
    case UPSTAIR_CONTRACT:

        break;
    case UPSTAIR_OK:
        A->test_flag.upstair = 0;
        A->leg_wheel_caculate.crossing_upstair_process = UPSTAIR_INIT;

        break;
    default:

        break;
    }
}

void wheel_leg_turn_around()
{

    for (uint8_t i = 0; i < 2; ++i)
    {

        /*1. turn the 3508 to the right position*/
        dm_motor_state[i].dm_motor_ctrpara.kp = 3.0f;
        dm_motor_state[i].dm_motor_ctrpara.kd = 0.7f;
        dm_motor_state[i].dm_motor_ctrpara.pos = 0.0f;
        dm_motor_state[i].dm_motor_ctrpara.vel = 0.0f;
        dm_motor_state[i].dm_motor_ctrpara.t_ff = 0.0f;
        /*2. */

        dm_motor_state[i].dm_motor_ctrpara.pos = 0.0f;
        dj_motor_state[i].dji_motor_ctrpara.current_set = 0.0f;

        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.vel = 0.0f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.t_ff = 0.0f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.kp = 50.3f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.kd = 0.6f;

        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.vel = 0.0f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.t_ff = 0.0f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.kp = 70.3f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.kd = 0.62f;
        float pos_get = dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.pos;
        float pos2_get = dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.pos;
        switch (leg_wheel_turn_around.state[i])
        {
        case 0:
            leg_wheel_turn_around.joint1_pos_set[i] = pos_get;
            leg_wheel_turn_around.joint2_pos_set[i] = pos2_get;
            leg_wheel_turn_around.state[i] = 1;
            break;
        case 1:

            if (i == 0)
            {
                leg_wheel_turn_around.joint1_pos_target[i] = 2.6f;
                leg_wheel_turn_around.joint2_pos_target[i] = 0.9f;
            }
            else
            {
                leg_wheel_turn_around.joint1_pos_target[i] = -2.6f;
                leg_wheel_turn_around.joint2_pos_target[i] = -0.9f;
            }
            if (leg_wheel_turn_around.joint1_pos_set[i] > leg_wheel_turn_around.joint1_pos_target[i] + 0.05f)
            {
                leg_wheel_turn_around.joint1_pos_set[i] -= 1 * dwt_period_calculate;
            }
            else if (leg_wheel_turn_around.joint1_pos_set[i] < leg_wheel_turn_around.joint1_pos_target[i] - 0.05f)
            {
                leg_wheel_turn_around.joint1_pos_set[i] += 1 * dwt_period_calculate;
            }
            else if (leg_wheel_turn_around.joint2_pos_set[i] > leg_wheel_turn_around.joint2_pos_target[i] + 0.05f)
            {
                leg_wheel_turn_around.joint2_pos_set[i] -= 2 * dwt_period_calculate;
            }
            else if (leg_wheel_turn_around.joint2_pos_set[i] < leg_wheel_turn_around.joint2_pos_target[i] - 0.05f)
            {
                leg_wheel_turn_around.joint2_pos_set[i] += 2 * dwt_period_calculate;
            }
            else
            {
                leg_wheel_turn_around.state[i] = 2;
            }
            break;

        case 2:
            if (i == 0)
            {
                leg_wheel_turn_around.joint1_pos_target[i] = -0.1f;
                leg_wheel_turn_around.joint2_pos_target[i] = 0.5f;
            }
            else
            {
                leg_wheel_turn_around.joint1_pos_target[i] = 0.1f;
                leg_wheel_turn_around.joint2_pos_target[i] = -0.5f;
            }
            if (leg_wheel_turn_around.joint1_pos_set[i] > leg_wheel_turn_around.joint1_pos_target[i] + 0.05f)
            {
                leg_wheel_turn_around.joint1_pos_set[i] -= 8 * dwt_period_calculate;
            }
            else if (leg_wheel_turn_around.joint1_pos_set[i] < leg_wheel_turn_around.joint1_pos_target[i] - 0.05f)
            {
                leg_wheel_turn_around.joint1_pos_set[i] += 8 * dwt_period_calculate;
            }
            else if (leg_wheel_turn_around.joint2_pos_set[i] > leg_wheel_turn_around.joint2_pos_target[i] + 0.05f)
            {
                leg_wheel_turn_around.joint2_pos_set[i] -= 1 * dwt_period_calculate;
            }
            else if (leg_wheel_turn_around.joint2_pos_set[i] < leg_wheel_turn_around.joint2_pos_target[i] - 0.05f)
            {
                leg_wheel_turn_around.joint2_pos_set[i] += 1 * dwt_period_calculate;
            }
            else
            {
                leg_wheel_turn_around.state[i] = 3;
            }

            break;
        case 3:

            break;
        }
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.pos = leg_wheel_turn_around.joint1_pos_set[i];
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.pos = leg_wheel_turn_around.joint2_pos_set[i];
        if (
            leg_wheel_turn_around.state[0] == 3 &&
            leg_wheel_turn_around.state[1] == 3)
        {
            acv.test_flag.turn_around = 0;
            leg_wheel_turn_around.state[0] = 0;
            leg_wheel_turn_around.state[1] = 0;
        }
    }
}

void wheel_leg_calculate(assemble_chassis_t *A)
{

    float L1 = A->chassis_config.chassis_para_config->leg_l1_length;
    float L2 = A->chassis_config.chassis_para_config->leg_l2_length;
    /*向前为+*/
    A->leg_wheel_caculate.leg_wheel_state.v = ((A->leg_wheel_caculate.G3_x_dot[0] + dj_motor_state[0].v) +
                                               (A->leg_wheel_caculate.G3_x_dot[1] - dj_motor_state[1].v)) /
                                              2;
    A->leg_wheel_caculate.leg_wheel_state.acc_x_bf = Butter_worth_Filter_calc(&filter_user.acc_x_bw, (A->sensor_state.ins_accl[X] -
                                                                                                      9.75f * (-arm_sin_f32(A->sensor_state.ins_angle[ANGLE_Y_ADDR]))));
    xvEstimateKF_Update(&vaEstimateKF, A->leg_wheel_caculate.leg_wheel_state.acc_x_bf, A->leg_wheel_caculate.leg_wheel_state.v);
    A->leg_wheel_caculate.leg_wheel_state.v_kf = vaEstimateKF.FilteredValue[0];
    if (A->test_flag.left_lift_off || A->test_flag.right_lift_off)
    {
        A->leg_wheel_caculate.leg_wheel_state.x = 0;
        A->leg_wheel_caculate.leg_wheel_state.x_set = 0;
    }
    A->leg_wheel_caculate.leg_wheel_state.x += A->leg_wheel_caculate.leg_wheel_state.v_kf * dwt_period_calculate;
    A->leg_wheel_caculate.leg_wheel_state.x_set += A->leg_wheel_caculate.leg_wheel_state.vx_set * dwt_period_calculate;

    VAL_LIMIT(A->leg_wheel_caculate.leg_wheel_state.x_set, A->leg_wheel_caculate.leg_wheel_state.x - 2.8f, A->leg_wheel_caculate.leg_wheel_state.x + 2.8f);
    A->leg_wheel_caculate.leg_wheel_state.v_err = 0.48f * A->leg_wheel_caculate.leg_wheel_state.vx_set - A->leg_wheel_caculate.leg_wheel_state.v_kf;
    VAL_LIMIT(A->leg_wheel_caculate.leg_wheel_state.v_err, -2.0f, 2.0f);
    A->leg_wheel_caculate.leg_wheel_state.x_err = A->leg_wheel_caculate.leg_wheel_state.x_set - A->leg_wheel_caculate.leg_wheel_state.x;
    // if (fabs(A->leg_wheel_caculate.leg_wheel_state.vx_set) > 1.5f)
    //     VAL_LIMIT(A->leg_wheel_caculate.leg_wheel_state.x_err, -0.8f, 0.8f);
    // else
    VAL_LIMIT(A->leg_wheel_caculate.leg_wheel_state.x_err,
              -5.0f + fabs(A->leg_wheel_caculate.leg_wheel_state.vx_set),
              5.0f - fabs(A->leg_wheel_caculate.leg_wheel_state.vx_set));
    /*向前为+*/
    A->leg_wheel_caculate.leg_wheel_state.pitch_err = 0.0f - (-A->sensor_state.ins_angle[ANGLE_Y_ADDR]);

    A->leg_wheel_caculate.leg_wheel_state.pitch_v_err = -(0 - A->sensor_state.ins_gyro[Y]);
    A->leg_wheel_caculate.leg_wheel_state.pitch_v_err_bw = Butter_worth_Filter_calc(&filter_user.pitch_v_bw, A->leg_wheel_caculate.leg_wheel_state.pitch_v_err);

    for (uint8_t i = 0; i < 2; ++i)
    { /*1.get  theta_3   leg_height  matrix_convert*/
        float theta_1;
        float theta_2;
        float theta_1_dot;
        float theta_2_dot;

        if (i == 1)
        {
            theta_1 = dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.pos;
            theta_2 = dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.pos + INIT_THETA2;
            theta_1_dot = dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.vel;
            theta_2_dot = dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.vel;
        }
        else
        {
            theta_1 = -dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.pos;
            theta_2 = -dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.pos + INIT_THETA2;
            theta_1_dot = -dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.vel;
            theta_2_dot = -dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.vel;
        }

        float sin_theta_1 = arm_sin_f32(theta_1);
        float cos_theta_1 = arm_cos_f32(theta_1);
        float sin_theta_2 = arm_sin_f32(theta_2);
        float cos_theta_2 = arm_cos_f32(theta_2);
        float sin_theta_1_2 = arm_sin_f32(theta_1 + theta_2);
        float cos_theta_1_2 = arm_cos_f32(theta_1 + theta_2);
        A->leg_wheel_caculate.G3_x[i] = cos_theta_1 * L1 + cos_theta_1_2 * L2;
        A->leg_wheel_caculate.G3_y[i] = sin_theta_1 * L1 + sin_theta_1_2 * L2;

        A->leg_wheel_caculate.G3_x_dot[i] = -L1 * theta_1_dot * sin_theta_1 -
                                            L2 * theta_1_dot * sin_theta_1_2 -
                                            L2 * theta_2_dot * sin_theta_1_2;
        A->leg_wheel_caculate.G3_y_dot[i] = L1 * theta_1_dot * cos_theta_1 +
                                            L2 * theta_1_dot * cos_theta_1_2 +
                                            L2 * theta_2_dot * cos_theta_1_2;

        A->leg_wheel_caculate.theta_1[i] = theta_1;
        A->leg_wheel_caculate.theta_2[i] = theta_2;
        float temp_1 = cos_theta_1 * L1 + cos_theta_1_2 * L2;
        float temp_2 = (sin_theta_1 * L1 + sin_theta_1_2 * L2);
        if (temp_2 != 0)
        {
            A->leg_wheel_caculate.theta_3[i] = atanf(temp_1 / temp_2);

            if (temp_2 < 0 && temp_1 < 0)
            {
                A->leg_wheel_caculate.theta_3[i] -= 3.1415926f;
            }
            else if (temp_2 < 0 && temp_1 > 0)
            {
                A->leg_wheel_caculate.theta_3[i] += 3.1415926f;
            }
        }

        float theta_3 = A->leg_wheel_caculate.theta_3[i];
        if (dwt_period_calculate != 0)
            A->leg_wheel_caculate.theta_3_dot[i] = (theta_3 - A->leg_wheel_caculate.theta_3_last[i]) / dwt_period_calculate;
        A->leg_wheel_caculate.theta_3_dot_bf[i] = Butter_worth_Filter_calc(&filter_user.theta3_dot_bw[i], A->leg_wheel_caculate.theta_3_dot[i]);
        A->leg_wheel_caculate.theta_3_last[i] = A->leg_wheel_caculate.theta_3[i];
        A->leg_wheel_caculate.theta_3_acc[i] = (A->leg_wheel_caculate.theta_3_dot[i] - A->leg_wheel_caculate.theta_3_dot_last[i]) / dwt_period_calculate;
        A->leg_wheel_caculate.theta_3_dot_last[i] = A->leg_wheel_caculate.theta_3_dot[i];

        float sin_theta_3 = arm_sin_f32(theta_3);
        float cos_theta_3 = arm_cos_f32(theta_3);

        A->leg_wheel_caculate.leg_wheel_state.alpha_err[i] =
            -A->leg_wheel_caculate.leg_wheel_state.pitch_err +
            0.0f - A->leg_wheel_caculate.theta_3[i];
        A->leg_wheel_caculate.leg_wheel_state.alpha_v_err[i] =
            // -A->leg_wheel_caculate.leg_wheel_state.pitch_v_err_bw +
            0.0f - A->leg_wheel_caculate.theta_3_dot_bf[i];

        A->leg_wheel_caculate.leg_wheel_state.leg_length[i] = sqrtf(L1 * L1 + L2 * L2 + 2 * L1 * L2 * (sin_theta_1 * sin_theta_1_2 + cos_theta_1 * cos_theta_1_2));
        A->leg_wheel_caculate.leg_wheel_state.leg_height[i] = A->leg_wheel_caculate.leg_wheel_state.leg_length[i] * cos_theta_3;
        A->leg_wheel_caculate.leg_wheel_state.leg_height[i] = Butter_worth_Filter_calc(&filter_user.leg_height_bw[i], A->leg_wheel_caculate.leg_wheel_state.leg_height[i]);
        A->leg_wheel_caculate.leg_wheel_state.leg_length_v[i] = (A->leg_wheel_caculate.leg_wheel_state.leg_length[i] - A->leg_wheel_caculate.leg_wheel_state.leg_length_last[i]) / dwt_period_calculate;
        A->leg_wheel_caculate.leg_wheel_state.leg_length_last[i] = A->leg_wheel_caculate.leg_wheel_state.leg_length[i];

        A->leg_wheel_caculate.leg_wheel_state.leg_length_acc[i] = (A->leg_wheel_caculate.leg_wheel_state.leg_length_v[i] - A->leg_wheel_caculate.leg_wheel_state.leg_length_v_last[i]) / dwt_period_calculate;
        A->leg_wheel_caculate.leg_wheel_state.leg_length_v_last[i] = A->leg_wheel_caculate.leg_wheel_state.leg_length_v[i];

        A->leg_wheel_caculate.matrix_convert[i][0] = (-L1 * sin_theta_1 - L2 * sin_theta_1_2) * sin_theta_3 + (L1 * cos_theta_1 + L2 * cos_theta_1_2) * cos_theta_3;
        A->leg_wheel_caculate.matrix_convert[i][1] = (-L1 * sin_theta_1 - L2 * sin_theta_1_2) * cos_theta_3 - (L1 * cos_theta_1 + L2 * cos_theta_1_2) * sin_theta_3;
        if (A->leg_wheel_caculate.leg_wheel_state.leg_length[i] != 0)
        {
            A->leg_wheel_caculate.matrix_convert[i][1] /= A->leg_wheel_caculate.leg_wheel_state.leg_length[i];
        }
        A->leg_wheel_caculate.matrix_convert[i][2] = -L2 * sin_theta_1_2 * sin_theta_3 + L2 * cos_theta_1_2 * cos_theta_3;
        A->leg_wheel_caculate.matrix_convert[i][3] = -L2 * sin_theta_1_2 * cos_theta_3 - L2 * cos_theta_1_2 * sin_theta_3;
        if (A->leg_wheel_caculate.leg_wheel_state.leg_length[i] != 0)
        {
            A->leg_wheel_caculate.matrix_convert[i][3] /= A->leg_wheel_caculate.leg_wheel_state.leg_length[i];
        }
        /**********************/
        if (A->rc_mode == WHEEL_LEG_MODE && A->test_flag.upstair != 1)
        {
            if (((fabs(A->leg_wheel_caculate.leg_wheel_state.alpha_err[i]) > 0.6f) && fabs(A->leg_wheel_caculate.leg_wheel_state.pitch_err) > 0.25f) ||
                (fabs(dm_motor_state[i].dm_motor_feedback.pos) > 0.6f + (A->leg_wheel_caculate.leg_wheel_state.leg_height_set[0] + A->leg_wheel_caculate.leg_wheel_state.leg_height[0]) / 2) ||
                (A->hardware_set.power_buffer < 20))
            {
                // if (A->leg_wheel_caculate.leg_wheel_state.leg_height_set[i] > 0.29f)
                // {
                A->test_flag.left_balance_init = 0;
                A->test_flag.right_balance_init = 0;
                // }
            }
        }
        /*2. N calculate*/

        if (i == 1)
        {
            A->leg_wheel_caculate.Pn[i] = (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.tor / L1 * sin_theta_2 + dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.tor / L2 * cos_theta_1_2) *
                                              fabs(sin_theta_1_2) +
                                          cos_theta_1_2 *
                                              (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.tor / L1 * cos_theta_2 + dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.tor / L2) +
                                          3.0f;
        }
        else
        {
            A->leg_wheel_caculate.Pn[i] = -(dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.tor / L1 * sin_theta_2 + dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.tor / L2 * cos_theta_1_2) *
                                              fabs(sin_theta_1_2) -
                                          cos_theta_1_2 *
                                              (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.tor / L1 * cos_theta_2 + dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.tor / L2) +
                                          3.0f;
        }

        if (A->test_flag.no_lift_test == 0)
        {
            if (A->leg_wheel_caculate.Pn[0] < 11.1f)
            {
                A->leg_wheel_caculate.leg_wheel_state.x = 0;
                A->leg_wheel_caculate.leg_wheel_state.x_set = 0;
                A->test_flag.left_lift_off = 1;
            }
            else if (A->leg_wheel_caculate.Pn[0] > 14.7f)
            {
                A->test_flag.left_lift_off = 0;
            }

            if (A->leg_wheel_caculate.Pn[1] < 11.1f)
            {
                A->leg_wheel_caculate.leg_wheel_state.x = 0;
                A->leg_wheel_caculate.leg_wheel_state.x_set = 0;
                A->test_flag.right_lift_off = 1;
            }
            else if (A->leg_wheel_caculate.Pn[1] > 14.7f)
            {
                A->test_flag.right_lift_off = 0;
            }
        }
        else
        {
            A->test_flag.left_lift_off = 0;
            A->test_flag.right_lift_off = 0;
        }
        if (i == 0)
        {
            A->leg_wheel_caculate.leg_consistant_conpensate = PID_calc(&A->leg_wheel_caculate.leg_consistant_pid[0],
                                                                       A->leg_wheel_caculate.leg_wheel_state.alpha_err[0] - A->leg_wheel_caculate.leg_wheel_state.alpha_err[1], 0);
        }
        // if (fabs(A->leg_wheel_caculate.leg_wheel_state.w_set) < 1.5f)
        // {
        //     A->leg_wheel_caculate.leg_wheel_state.w_set = sign(A->leg_wheel_caculate.leg_wheel_state.w_set) * A->leg_wheel_caculate.leg_wheel_state.w_set * A->leg_wheel_caculate.leg_wheel_state.w_set / 2.25f;
        // }
        // else if (fabs(A->leg_wheel_caculate.leg_wheel_state.w_set) < 1.2f)
        // {
        //     A->leg_wheel_caculate.leg_wheel_state.w_set = (A->leg_wheel_caculate.leg_wheel_state.w_set) / 2;
        // }
        /*3. lqr calulate*/
        if ((A->rc_mode == WHEEL_LEG_MODE || A->rc_mode == SPIN_LEG_MODE) && A->leg_wheel_caculate.leg_wheel_state.chassis_height > 0.2f)
        {
            PID_calc(&A->leg_wheel_caculate.gravity_fit_pid[0], A->leg_wheel_caculate.leg_wheel_state.pitch_err, 0);
        }
        else
        {
            A->leg_wheel_caculate.gravity_fit_pid[0].out = 0;
        }
        /* k11-   k12-   k23+   k24+   k25-  k26-*/
        A->leg_wheel_caculate.leg_wheel_state.output_wheel_torque[i] =
            A->leg_wheel_caculate.lqr_para[0].k11 * (A->leg_wheel_caculate.leg_wheel_state.x_err) +
            A->leg_wheel_caculate.lqr_para[0].k12 * A->leg_wheel_caculate.leg_wheel_state.v_err +
            A->leg_wheel_caculate.lqr_para[0].k13 * A->leg_wheel_caculate.leg_wheel_state.pitch_err +
            A->leg_wheel_caculate.lqr_para[0].k14 * A->leg_wheel_caculate.leg_wheel_state.pitch_v_err_bw +
            A->leg_wheel_caculate.lqr_para[0].k15 * A->leg_wheel_caculate.leg_wheel_state.alpha_err[i] +
            A->leg_wheel_caculate.lqr_para[0].k16 * A->leg_wheel_caculate.leg_wheel_state.alpha_v_err[i] -
            A->leg_wheel_caculate.leg_wheel_state.w_set * (2 * i - 1) -
            A->leg_wheel_caculate.leg_consistant_conpensate * (2 * i - 1) +
            A->leg_wheel_caculate.gravity_fit_pid[0].out - 2.0f +
            (A->leg_wheel_caculate.leg_wheel_state.leg_height_set[i] - A->chassis_config.chassis_para_config->chassis_offset_height) * 10;
        ;
        /* k21+   k22+   k23-   k24-   k25+  k26+*/
        A->leg_wheel_caculate.leg_wheel_state.output_joint_torque[i] =
            A->leg_wheel_caculate.lqr_para[0].k21 * (A->leg_wheel_caculate.leg_wheel_state.x_err) +
            A->leg_wheel_caculate.lqr_para[0].k22 * A->leg_wheel_caculate.leg_wheel_state.v_err +
            A->leg_wheel_caculate.lqr_para[0].k23 * A->leg_wheel_caculate.leg_wheel_state.pitch_err +
            A->leg_wheel_caculate.lqr_para[0].k24 * A->leg_wheel_caculate.leg_wheel_state.pitch_v_err_bw +
            A->leg_wheel_caculate.lqr_para[0].k25 * A->leg_wheel_caculate.leg_wheel_state.alpha_err[i] +
            A->leg_wheel_caculate.lqr_para[0].k26 * A->leg_wheel_caculate.leg_wheel_state.alpha_v_err[i] -
            A->leg_wheel_caculate.leg_wheel_state.w_set * 0.02f * (2 * i - 1) +
            A->leg_wheel_caculate.leg_consistant_conpensate * (2 * i - 1) +
            // -
            // A->leg_wheel_caculate.gravity_fit_pid[0].out +
            1.5f -
            (A->leg_wheel_caculate.leg_wheel_state.leg_height_set[i] - A->chassis_config.chassis_para_config->chassis_offset_height) * 10;

        if (A->rc_mode == UPSTAIR_LEG_MODE &&
            (A->helm_omni_state.upstair_process == UPSTAIR_UP || A->helm_omni_state.upstair_process == UPSTAIR_CONTRACT))
        {
            A->helm_omni_state.output_joint_forward_torque[i] =
                A->leg_wheel_caculate.lqr_para[2].k22 * (0 - A->leg_wheel_caculate.leg_wheel_state.v_kf) +
                A->leg_wheel_caculate.lqr_para[2].k23 * A->leg_wheel_caculate.leg_wheel_state.pitch_err +
                A->leg_wheel_caculate.lqr_para[2].k24 * A->leg_wheel_caculate.leg_wheel_state.pitch_v_err_bw +
                A->leg_wheel_caculate.lqr_para[2].k25 * A->leg_wheel_caculate.leg_wheel_state.alpha_err[i] +
                A->leg_wheel_caculate.lqr_para[2].k26 * A->leg_wheel_caculate.leg_wheel_state.alpha_v_err[i] +
                A->leg_wheel_caculate.leg_consistant_conpensate * (2 * i - 1) +
                1.6f;
        }
        else
        {
            A->helm_omni_state.output_joint_forward_torque[i] =
                A->leg_wheel_caculate.lqr_para[1].k22 * fabs(arm_cos_f32(A->helm_omni_state.helm_angle_set[i])) * (0.8f * A->helm_omni_state.vx_set - A->leg_wheel_caculate.leg_wheel_state.v_kf) +
                A->leg_wheel_caculate.lqr_para[1].k23 * A->leg_wheel_caculate.leg_wheel_state.pitch_err +
                A->leg_wheel_caculate.lqr_para[1].k24 * A->leg_wheel_caculate.leg_wheel_state.pitch_v_err_bw +
                A->leg_wheel_caculate.lqr_para[1].k25 * A->leg_wheel_caculate.leg_wheel_state.alpha_err[i] +
                A->leg_wheel_caculate.lqr_para[1].k26 * A->leg_wheel_caculate.leg_wheel_state.alpha_v_err[i] -
                A->helm_omni_state.w_set * 0.07f * (2 * i - 1) +
                A->leg_wheel_caculate.leg_consistant_conpensate * 3 * (2 * i - 1) +
                // -
                // A->leg_wheel_caculate.gravity_fit_pid[0].out +
                0;
        }
        if (i == 0 && A->test_flag.left_lift_off)
        {
            A->leg_wheel_caculate.leg_wheel_state.output_wheel_torque[i] =
                0;
            // A->leg_wheel_caculate.lqr_para[0].k15 * A->leg_wheel_caculate.leg_wheel_state.alpha_err[i] +
            // A->leg_wheel_caculate.lqr_para[0].k16 * A->leg_wheel_caculate.leg_wheel_state.alpha_v_err[i];

            A->leg_wheel_caculate.leg_wheel_state.output_joint_torque[i] =
                (A->leg_wheel_caculate.lqr_para[0].k25 * A->leg_wheel_caculate.leg_wheel_state.alpha_err[i] +
                 A->leg_wheel_caculate.lqr_para[0].k26 * A->leg_wheel_caculate.leg_wheel_state.alpha_v_err[i]) /
                7;
        }
        else if (i == 1 && A->test_flag.right_lift_off)
        {
            A->leg_wheel_caculate.leg_wheel_state.output_wheel_torque[i] =
                0;
            // A->leg_wheel_caculate.lqr_para[0].k15 * A->leg_wheel_caculate.leg_wheel_state.alpha_err[i] +
            // A->leg_wheel_caculate.lqr_para[0].k16 * A->leg_wheel_caculate.leg_wheel_state.alpha_v_err[i];

            A->leg_wheel_caculate.leg_wheel_state.output_joint_torque[i] =
                (A->leg_wheel_caculate.lqr_para[0].k25 * A->leg_wheel_caculate.leg_wheel_state.alpha_err[i] +
                 A->leg_wheel_caculate.lqr_para[0].k26 * A->leg_wheel_caculate.leg_wheel_state.alpha_v_err[i]) /
                7;
        }
        A->leg_wheel_caculate.Tp[i] = A->leg_wheel_caculate.leg_wheel_state.output_joint_torque[i];

        if (A->rc_mode == WHEEL_NORMAL_MODE || A->rc_mode == UPSTAIR_LEG_MODE)
            A->leg_wheel_caculate.Tp[i] = A->helm_omni_state.output_joint_forward_torque[i];

        /*************************************/

        VAL_LIMIT(A->leg_wheel_caculate.Tp[i], -23.13f, 23.13f);
        VAL_LIMIT(A->leg_wheel_caculate.leg_wheel_state.output_wheel_torque[i], -9.3f, 9.3f);

        /*4. vertical calculate*/

        PID_calc(&A->leg_wheel_caculate.leg_roll_pid[0], A->sensor_state.ins_angle[ANGLE_X_ADDR], 0);
        if (fabs(A->leg_wheel_caculate.leg_roll_pid[0].error[0]) < 0.001f)
        {
            A->leg_wheel_caculate.leg_roll_pid[0].Iout = 0;
        }

        A->leg_wheel_caculate.leg_wheel_state.yaw_v_bw = Butter_worth_Filter_calc(&filter_user.yaw_v_bw, A->sensor_state.ins_gyro[YAW_ADDR]);

        // if (i == 0 && A->test_flag.left_lift_off)
        // {
        //     PID_calc(&A->leg_wheel_caculate.leg_vertical_pid[i], A->leg_wheel_caculate.leg_wheel_state.leg_height[i],
        //              A->leg_wheel_caculate.leg_wheel_state.leg_height_set[i]);
        //     if (fabs(A->leg_wheel_caculate.leg_vertical_pid[i].error[0]) < 0.002f)
        //     {
        //         A->leg_wheel_caculate.leg_vertical_pid[i].Iout *= 0.95f;
        //     }
        // }
        // else if (i == 1 && A->test_flag.right_lift_off)
        // {
        //     PID_calc(&A->leg_wheel_caculate.leg_vertical_pid[i], A->leg_wheel_caculate.leg_wheel_state.leg_height[i],
        //              A->leg_wheel_caculate.leg_wheel_state.leg_height_set[i]);
        //     if (fabs(A->leg_wheel_caculate.leg_vertical_pid[i].error[0]) < 0.002f)
        //     {
        //         A->leg_wheel_caculate.leg_vertical_pid[i].Iout *= 0.95f;
        //     }
        // }
        // else
        // {
        //     PID_calc(&A->leg_wheel_caculate.leg_vertical_pid[i], A->leg_wheel_caculate.leg_wheel_state.leg_height[i],
        //              A->leg_wheel_caculate.leg_wheel_state.leg_height_set[i] - (2 * i - 1) * A->leg_wheel_caculate.leg_roll_pid[0].out +
        //                  (2 * i - 1) * A->leg_wheel_caculate.leg_wheel_state.yaw_v_bw * A->leg_wheel_caculate.leg_wheel_state.v_kf / 80);
        //     if (fabs(A->leg_wheel_caculate.leg_vertical_pid[i].error[0]) < 0.002f)
        //     {
        //         A->leg_wheel_caculate.leg_vertical_pid[i].Iout *= 0.95f;
        //     }
        // }
        if (A->rc_mode == WHEEL_NORMAL_MODE)
        {
            A->leg_wheel_caculate.leg_wheel_state.leg_height_set[i] = 0.2f + fabs(A->leg_wheel_caculate.leg_wheel_state.pitch_err) / 8;
            PID_calc(&A->leg_wheel_caculate.leg_vertical_pid[i], A->leg_wheel_caculate.leg_wheel_state.leg_height[i],
                     A->leg_wheel_caculate.leg_wheel_state.leg_height_set[i] - (2 * i - 1) * A->leg_wheel_caculate.leg_roll_pid[0].out +
                         (2 * i - 1) * A->leg_wheel_caculate.leg_wheel_state.yaw_v_bw * A->leg_wheel_caculate.leg_wheel_state.v_kf / 120);
            if (fabs(A->leg_wheel_caculate.leg_vertical_pid[i].error[0]) < 0.002f)
            {
                A->leg_wheel_caculate.leg_vertical_pid[i].Iout *= 0.95f;
            }
            if (cos_theta_3 != 0)
                A->leg_wheel_caculate.F[i] = (A->chassis_config.chassis_para_config->chassis_weight / cos_theta_3 + A->leg_wheel_caculate.leg_vertical_pid[i].out) / 6;
        }

        else if (A->rc_mode == UPSTAIR_LEG_MODE &&
                 (A->helm_omni_state.upstair_process == UPSTAIR_UP))
        {
            A->leg_wheel_caculate.leg_wheel_state.leg_height_set[i] = 0.3f;
            PID_calc(&A->leg_wheel_caculate.leg_vertical_pid[i], A->leg_wheel_caculate.leg_wheel_state.leg_height[i],
                     A->leg_wheel_caculate.leg_wheel_state.leg_height_set[i] - (2 * i - 1) * A->leg_wheel_caculate.leg_roll_pid[0].out);
            if (fabs(A->leg_wheel_caculate.leg_vertical_pid[i].error[0]) < 0.002f)
            {
                A->leg_wheel_caculate.leg_vertical_pid[i].Iout *= 0.95f;
            }
            if (cos_theta_3 != 0)
                A->leg_wheel_caculate.F[i] = (A->chassis_config.chassis_para_config->chassis_weight * 7.2f + A->leg_wheel_caculate.leg_vertical_pid[i].out);
        }
        else if (A->rc_mode == UPSTAIR_LEG_MODE &&
                 (A->helm_omni_state.upstair_process == UPSTAIR_CONTRACT))
        {
            A->leg_wheel_caculate.leg_wheel_state.leg_height_set[i] = 0.2f;
            PID_calc(&A->leg_wheel_caculate.leg_vertical_pid[i], A->leg_wheel_caculate.leg_wheel_state.leg_height[i],
                     A->leg_wheel_caculate.leg_wheel_state.leg_height_set[i] - (2 * i - 1) * A->leg_wheel_caculate.leg_roll_pid[0].out);
            if (fabs(A->leg_wheel_caculate.leg_vertical_pid[i].error[0]) < 0.002f)
            {
                A->leg_wheel_caculate.leg_vertical_pid[i].Iout *= 0.95f;
            }
            if (cos_theta_3 != 0)
                A->leg_wheel_caculate.F[i] = (-A->chassis_config.chassis_para_config->chassis_weight / 2.9f + A->leg_wheel_caculate.leg_vertical_pid[i].out);
        }
        else if (A->rc_mode == UPSTAIR_LEG_MODE)
        {
            A->leg_wheel_caculate.F[i] = 0;
        }
        else
        {
            PID_calc(&A->leg_wheel_caculate.leg_vertical_pid[i], A->leg_wheel_caculate.leg_wheel_state.leg_height[i],
                     A->leg_wheel_caculate.leg_wheel_state.leg_height_set[i] - (2 * i - 1) * A->leg_wheel_caculate.leg_roll_pid[0].out);
            if (fabs(A->leg_wheel_caculate.leg_vertical_pid[i].error[0]) < 0.002f)
            {
                A->leg_wheel_caculate.leg_vertical_pid[i].Iout *= 0.95f;
            }
            if (cos_theta_3 != 0)
                A->leg_wheel_caculate.F[i] = A->chassis_config.chassis_para_config->chassis_weight + A->leg_wheel_caculate.leg_vertical_pid[i].out +
                                             (2 * i - 1) * A->leg_wheel_caculate.leg_wheel_state.yaw_v_bw * A->leg_wheel_caculate.leg_wheel_state.v_kf * 2.3f;
        }

        /*************************************/
        VAL_LIMIT(A->leg_wheel_caculate.F[i], -190.25f, 190.25f);

        /*5. calulate VMC*/
        A->leg_wheel_caculate.T1[i] = (A->leg_wheel_caculate.matrix_convert[i][0] * A->leg_wheel_caculate.F[i] + A->leg_wheel_caculate.matrix_convert[i][1] * A->leg_wheel_caculate.Tp[i]);
        A->leg_wheel_caculate.T2[i] = (A->leg_wheel_caculate.matrix_convert[i][2] * A->leg_wheel_caculate.F[i] + A->leg_wheel_caculate.matrix_convert[i][3] * A->leg_wheel_caculate.Tp[i]);

        VAL_LIMIT(A->leg_wheel_caculate.T1[i], -19.0f, 19.0f);
        VAL_LIMIT(A->leg_wheel_caculate.T2[i], -19.0f, 19.0f);
        /*6. output and limit */

        ///////JOINT PARAMETER SETTING///////////
        if (A->rc_mode == WHEEL_LEG_MODE || A->rc_mode == SPIN_LEG_MODE)
        {
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.pos = 0.0f;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.vel = 0.0f;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.kp = 0.0f;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.kd = 0.0f;

            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.pos = 0.0f;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.vel = 0.0f;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.kp = 0.0f;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.kd = 0.43f;
        }
        else if (A->rc_mode == CROSSING_UPSTAIR_LEG_MODE)
        {
            // dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.pos = 0.0f;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.vel = 0.0f;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.kp =
                50.0f;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.kd =
                0.3f;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.t_ff = 0.0f;

            // dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.pos = 0.0f;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.vel = 0.0f;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.kp =
                50.0f;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.kd =
                0.3f;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.t_ff = 0.0f;
        }
        ///////CROSSING UPSTAIR JOINT PARAMETER SETTING///////////
        if (A->rc_mode == CROSSING_UPSTAIR_LEG_MODE)
        {
            A->test_flag.left_balance_init = 0;
            A->test_flag.right_balance_init = 0;
            float joint1_set_pos = 0;
            float joint2_set_pos = 0;
            float joint2_rate = 1;
            float dead_zone = 0.03f;

            if (A->leg_wheel_caculate.crossing_upstair_process == UPSTAIR_INIT)
                A->leg_wheel_caculate.crossing_upstair_process = UPSTAIR_OK;
            switch (A->leg_wheel_caculate.crossing_upstair_process)
            {
            case UPSTAIR_INIT:

            case UPSTAIR_OK:
                joint1_set_pos = 0.0f;
                joint2_set_pos = 0.0f;
                break;
            case UPSTAIR_UP:
                joint1_set_pos = -0.735f;
                joint2_set_pos = -0.45f;
                joint2_rate = 0.2f;
                break;
            case UPSTAIR_CONTRACT:
                joint1_set_pos = 0.4f;
                joint2_set_pos = -0.01f;
                break;
            default:
                break;
            }

            if (i == 0)
            {
                joint1_set_pos = -joint1_set_pos;
                joint2_set_pos = -joint2_set_pos;
            }

            if (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.pos > joint1_set_pos + dead_zone)
            {
                dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.pos = ramp_calc(&A->helm_omni_state.joint1_rp[i], -A->helm_omni_state.init_speed);
            }
            else if (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.pos < joint1_set_pos - dead_zone)
            {
                dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.pos = ramp_calc(&A->helm_omni_state.joint1_rp[i], A->helm_omni_state.init_speed);
            }
            else
            {
                A->leg_wheel_caculate.joint1_ok[i] = 1;
                dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.pos = ramp_calc(&A->helm_omni_state.joint1_rp[i], 0.0f);
            }

            if (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.pos > joint2_set_pos + dead_zone)
            {
                dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.pos = ramp_calc(&A->helm_omni_state.joint2_rp[i], -joint2_rate * A->helm_omni_state.init_speed);
            }
            else if (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.pos < joint2_set_pos - dead_zone)
            {
                dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.pos = ramp_calc(&A->helm_omni_state.joint2_rp[i], joint2_rate * A->helm_omni_state.init_speed);
            }
            else
            {
                A->leg_wheel_caculate.joint2_ok[i] = 1;
                dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.pos = ramp_calc(&A->helm_omni_state.joint2_rp[i], 0.0f);
            }

            if (A->leg_wheel_caculate.joint1_ok[0] &&
                A->leg_wheel_caculate.joint1_ok[1] &&
                A->leg_wheel_caculate.joint2_ok[0] &&
                A->leg_wheel_caculate.joint2_ok[1] &&
                (i == 1))
            {
                A->leg_wheel_caculate.joint1_ok[0] = 0;
                A->leg_wheel_caculate.joint1_ok[1] = 0;
                A->leg_wheel_caculate.joint2_ok[0] = 0;
                A->leg_wheel_caculate.joint2_ok[1] = 0;
                if (A->leg_wheel_caculate.crossing_upstair_process == UPSTAIR_UP)
                {
                    A->leg_wheel_caculate.crossing_upstair_process = UPSTAIR_CONTRACT;
                }
                else if (A->leg_wheel_caculate.crossing_upstair_process == UPSTAIR_CONTRACT)
                {
                    A->leg_wheel_caculate.crossing_upstair_process = UPSTAIR_OK;
                }
            }
        }
        ///////LEGWHEEL OUTPUT SETTING///////////
        if (A->test_flag.leg_output == 1)
        {

            if (i == 0)
            {
                if (A->leg_wheel_caculate.theta_1[i] > -0.4f)
                    dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.t_ff = -A->chassis_config.chassis_para_config->joint1_3_forward_torque * (A->leg_wheel_caculate.theta_1[i] * 2.5f + 1.0f) +
                                                                                         -Joint_Friction_Compensation(A->leg_wheel_caculate.T1[i], 0.0005f);
                else
                    dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.t_ff = -Joint_Friction_Compensation(A->leg_wheel_caculate.T1[i], 0.0005f);
                dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.t_ff = -Joint_Friction_Compensation(A->leg_wheel_caculate.T2[i], 0.0005f);
            }
            else
            {
                if (A->leg_wheel_caculate.theta_1[i] > -0.4f)
                    dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.t_ff = A->chassis_config.chassis_para_config->joint1_3_forward_torque * (A->leg_wheel_caculate.theta_1[i] * 2.5f + 1.0f) +
                                                                                         Joint_Friction_Compensation(A->leg_wheel_caculate.T1[i], 0.0005f);
                else
                    dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.t_ff = Joint_Friction_Compensation(A->leg_wheel_caculate.T1[i], 0.0005f);
                dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.t_ff = Joint_Friction_Compensation(A->leg_wheel_caculate.T2[i], 0.0005f);
            }
            VAL_LIMIT(dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.t_ff, -20.0f, 20.0f);
            VAL_LIMIT(dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.t_ff, -20.0f, 20.0f);
        }
        if (A->test_flag.wheel_output == 1)
        {
            dm_motor_state[i].dm_motor_ctrpara.kp = 3.0f;
            dm_motor_state[i].dm_motor_ctrpara.kd = 0.7f;
            dm_motor_state[i].dm_motor_ctrpara.pos = 0.0f;
            dm_motor_state[i].dm_motor_ctrpara.vel = 0.0f;
            dm_motor_state[i].dm_motor_ctrpara.t_ff = 0.0f;

            // circle_PID_calc(&A->helm_omni_state.helm_angle_pid[i],
            //                 dm_motor_state[i].dm_motor_feedback.pos,
            //                 0);
            if (i == 0)
            {
                dj_motor_state[i].dji_motor_ctrpara.current_set = -Joint_Friction_Compensation(A->leg_wheel_caculate.leg_wheel_state.output_wheel_torque[i], 0.0003f) *
                                                                  REAL_T_TO_REAL_I * REAL_I_TO_CURRENT_SET;
            }
            else
            {
                dj_motor_state[i].dji_motor_ctrpara.current_set = Joint_Friction_Compensation(A->leg_wheel_caculate.leg_wheel_state.output_wheel_torque[i], 0.0003f) *
                                                                  REAL_T_TO_REAL_I * REAL_I_TO_CURRENT_SET;
            }
            VAL_LIMIT(dj_motor_state[i].dji_motor_ctrpara.current_set, -15000, 15000);
        }
        // }
    }

    A->leg_wheel_caculate.leg_wheel_state.chassis_height = (A->leg_wheel_caculate.leg_wheel_state.leg_height[0] + A->leg_wheel_caculate.leg_wheel_state.leg_height[1]) / 2;
}
float angle_diff[2] = {0};
void helm_omni_merge_calculate(assemble_chassis_t *A)
{
    // calculate the helm omni merge
    helm_omni_state_t *H = &A->helm_omni_state;
    // Coordinate s is earth coordinate
    // go forward is x +
    // go left is y +
    if (H->vx_set == 0)
    {
        H->vx_set = 0.00001f;
    }
    // if (H->vy_set == 0)
    // {
    //     H->vy_set = 0.00001f;
    // }
    float joint1_set_pos = 0;
    float joint2_set_pos = 0;
    uint8_t joint1_init_ok[2] = {0};
    uint8_t joint2_init_ok[2] = {0};
    for (uint8_t i = 0; i < 2; i++)
    {
        // if (i == 1)
        // {

        joint1_set_pos = -0.075f + fabs(A->leg_wheel_caculate.leg_wheel_state.pitch_err) / 7 - (2 * i - 1) * A->leg_wheel_caculate.leg_roll_pid[0].error[0] / 2.4f;
        joint2_set_pos = -0.13f - fabs(A->leg_wheel_caculate.leg_wheel_state.pitch_err) / 7 + (2 * i - 1) * A->leg_wheel_caculate.leg_roll_pid[0].error[0] / 1.3f;

        VAL_LIMIT(joint1_set_pos, -0.5f, 0.6f);
        VAL_LIMIT(joint2_set_pos, -0.91f, 0.0f);
        if (i == 0)
        {

            joint1_set_pos = -joint1_set_pos;
            joint2_set_pos = -joint2_set_pos;
        }

        float dead_zone = 0.03f;

        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.vel = 0.0f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.t_ff = // 0;
            A->leg_wheel_caculate.T1[i];

        if (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.pos > joint1_set_pos + dead_zone)
        {
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.pos = ramp_calc(&H->joint1_rp[i], -H->init_speed);
        }
        else if (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.pos < joint1_set_pos - dead_zone)
        {
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.pos = ramp_calc(&H->joint1_rp[i], H->init_speed);
        }
        else
        {
            joint1_init_ok[i] = 1;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.pos = ramp_calc(&H->joint1_rp[i], 0.0f);
        }

        if (A->rc_mode == UPSTAIR_LEG_MODE &&
            A->helm_omni_state.upstair_process >= UPSTAIR_UP &&
            A->helm_omni_state.upstair_process <= UPSTAIR_CONTRACT)
        {
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.kp = 0.0f;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.kd = 0.0f;
        }
        else
        {
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.kp = 79.6f;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.kd = 1.2f;
        }

        //
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.vel = 0.0f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.t_ff = // 0;
            A->leg_wheel_caculate.T2[i];

        if (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.pos > joint2_set_pos + dead_zone)
        {
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.pos = ramp_calc(&H->joint2_rp[i], -H->init_speed);
        }
        else if (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.pos < joint2_set_pos - dead_zone)
        {
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.pos = ramp_calc(&H->joint2_rp[i], H->init_speed);
        }
        else
        {
            joint2_init_ok[i] = 1;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.pos = ramp_calc(&H->joint2_rp[i], 0.0f);
        }

        if (A->rc_mode == UPSTAIR_LEG_MODE &&
            A->helm_omni_state.upstair_process >= UPSTAIR_UP &&
            A->helm_omni_state.upstair_process <= UPSTAIR_CONTRACT)
        {
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.kp = 0.0f;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.kd = 0.0f;
        }
        else
        {
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.kp = 79.6f;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.kd = 1.2f;
        }
        if (i == 0)
        {
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.t_ff = -dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.t_ff;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.t_ff = -dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.t_ff;
        }

        if (A->rc_mode == SPIN_NORMAL_MODE)
        {
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.t_ff = 0;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.t_ff = 0;
        }

        if (joint1_init_ok[i] && joint2_init_ok[i])
        {
            if (i == 0)
            {
                A->test_flag.left_balance_init = 1;
            }
            else
            {

                A->test_flag.right_balance_init = 1;
            }
        }
        else
        {
            if (i == 0)
            {
                A->test_flag.left_balance_init = 0;
            }
            else
            {

                A->test_flag.right_balance_init = 0;
            }
        }

        float wheel_vx_set = 0;
        if (((fabs(H->vx_set) < 0.03f && (fabs(H->vy_set) > 0.01f && fabs(H->vy_set) < 1.0f) && fabs(H->w_set) < 0.19f) ||
             ((fabs(H->vx_set) < 0.03f && fabs(H->vy_set) > 1.0f))) &&
            ((fabs(H->vx_set) > 2.33f)) &&
            ((fabs(H->vy_set) > 2.33f)) &&
            (A->rc_mode == WHEEL_NORMAL_MODE))
        {

            wheel_vx_set = H->vx_set - (2 * i - 1) * H->w_set / 3.5f;
        }
        else
        {
            wheel_vx_set = H->vx_set - (2 * i - 1) * H->w_set / 2;
            // wheel_vx_set = H->vx_set;
        }
        float wheel_vy_set = H->vy_set;
        if (wheel_vx_set == 0)
            wheel_vx_set = 0.0001f;
        float cnd_s_angle_set = atanf(wheel_vy_set / wheel_vx_set); // clockwise is +
        if (wheel_vx_set < 0)
            cnd_s_angle_set += 3.1415926f;
        else if (wheel_vy_set < 0 && wheel_vx_set > 0)
            cnd_s_angle_set += 6.283184f;

        H->chassis_angle = -A->helm_omni_state.chassis_angle_set + A->sensor_state.ins_angle[ANGLE_Z_ADDR];
        H->helm_angle_set[i] = loop_float_constrain(cnd_s_angle_set, 0, 6.283185f); // chassis angle anticlockwise is +
        H->helm_angle_set[i] = -H->helm_angle_set[i];

        dm_motor_state[i].dm_motor_ctrpara.pos = H->helm_angle_set[i];

        H->wheel_speed_set[i] = sqrt(wheel_vx_set * wheel_vx_set + wheel_vy_set * wheel_vy_set);
        // H->wheel_speed_set[i] = fabs(arm_cos_f32(H->chassis_angle) * H->vx_set) + fabs(arm_sin_f32(H->chassis_angle + H->helm_angle_set[i]) * H->vy_set);
        // angle_diff[i] = loop_float_constrain(dm_motor_state[i].dm_motor_ctrpara.pos - dm_motor_state[i].dm_motor_feedback.pos, 0, 6.283185f);
        // if (angle_diff[i] > 3.14159f / 2 && angle_diff[i] < 3.14159f * 3 / 2)
        // {
        //     H->wheel_speed_set[i] = -H->wheel_speed_set[i];
        //     dm_motor_state[i].dm_motor_ctrpara.pos -= 3.1415926f;
        // }

        if (((fabs(H->vx_set) < 0.03f && fabs(H->vy_set) > 0.01f)) &&
            (A->rc_mode == WHEEL_NORMAL_MODE))
        {
            /*none*/
            if (H->vy_set < 0)
            {

                if (dm_motor_state[i].dm_motor_ctrpara.pos < -3.1415926f / 2)
                {
                    dm_motor_state[i].dm_motor_ctrpara.pos = 3.1415926f + dm_motor_state[i].dm_motor_ctrpara.pos;
                    H->wheel_speed_set[i] = -H->wheel_speed_set[i];
                }
            }
        }
        else
        {
            if (dm_motor_state[i].dm_motor_ctrpara.pos < -3.1415926f / 2)
            {
                dm_motor_state[i].dm_motor_ctrpara.pos = 3.1415926f + dm_motor_state[i].dm_motor_ctrpara.pos;
                H->wheel_speed_set[i] = -H->wheel_speed_set[i];
            }
            else if (dm_motor_state[i].dm_motor_ctrpara.pos > 3.1415926f / 2)
            {
                dm_motor_state[i].dm_motor_ctrpara.pos = -3.1415926f + dm_motor_state[i].dm_motor_ctrpara.pos;
                H->wheel_speed_set[i] = -H->wheel_speed_set[i];
            }

            if (dm_motor_state[i].dm_motor_ctrpara.pos < -3.1415926f / 2)
            {
                dm_motor_state[i].dm_motor_ctrpara.pos = 3.1415926f + dm_motor_state[i].dm_motor_ctrpara.pos;
                H->wheel_speed_set[i] = -H->wheel_speed_set[i];
            }
        }

        static float last_dm_pos[2] = {0};

        if ((fabs(H->vx_set) < 0.01f && fabs(H->vy_set) < 0.01f && fabs(H->w_set) < 0.12f) && (A->rc_mode == WHEEL_NORMAL_MODE))
        {
            dm_motor_state[i].dm_motor_ctrpara.pos = last_dm_pos[i];
        }
        else
        {
            last_dm_pos[i] = dm_motor_state[i].dm_motor_ctrpara.pos;
        }

        if (i == 0)
        {
            H->wheel_speed_set[i] = -H->wheel_speed_set[i];
        }
        H->wheel_degrade_gain[i] = 1;
        // H->wheel_degrade_gain[i] = 1 - loop_float_constrain(dm_motor_state[i].dm_motor_ctrpara.pos - dm_motor_state[i].dm_motor_feedback.pos, 0, 0.7753f);
        // if (H->wheel_degrade_gain[i] < 0.5f)
        // {
        //     H->wheel_degrade_gain[i] = 0.5f;
        // }
        H->wheel_speed_set[i] *= H->wheel_degrade_gain[i];

        H->output_wheel_current[i] = PID_calc(&H->wheel_speed_pid[i], -dj_motor_state[i].v, H->wheel_speed_set[i]);

        H->output_helm_torque[i] = PID_calc(&H->helm_angle_pid[i],
                                            dm_motor_state[i].dm_motor_feedback.pos,
                                            dm_motor_state[i].dm_motor_ctrpara.pos);

        /*output*/

        if (A->rc_mode == UPSTAIR_LEG_MODE)
        {
            dm_motor_state[i].dm_motor_ctrpara.pos = (2 * i - 1) * 3.1415926f / 3.5f;
        }
        dm_motor_state[i].dm_motor_ctrpara.kp = 3.4f;
        dm_motor_state[i].dm_motor_ctrpara.kd = 0.29f;
        // dm_motor_state[i].dm_motor_ctrpara.t_ff = H->output_helm_torque[i];
        // dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.t_ff = fabs(H->w_set) / 100 * (2 * i - 1);
        // dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.t_ff = -fabs(H->w_set) / 100 * (2 * i - 1);
        dj_motor_state[i].dji_motor_ctrpara.current_set = H->output_wheel_current[i];
    }
}

void clear_legwheelmode_para()
{
    acv.test_flag.leg_output = 0;
    acv.test_flag.wheel_output = 0;
    acv.test_flag.turn_around = 0;
    ramp_init(&acv.leg_wheel_caculate.vx_rp, 0.001f, 4.0f, -4.0f);

    for (uint8_t i = 0; i < 4; ++i)
    {
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i].dm_motor_ctrpara.vel = 0.0f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i].dm_motor_ctrpara.t_ff = 0.0f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i].dm_motor_ctrpara.pos = 0.0f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i].dm_motor_ctrpara.kp = 0.0f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i].dm_motor_ctrpara.kd = 0.0f;
    }
    for (uint8_t i = 0; i < 2; ++i)
    {

        acv.leg_wheel_caculate.T1[i] = 0.0f;
        acv.leg_wheel_caculate.T2[i] = 0.0f;
        acv.leg_wheel_caculate.F[i] = 0.0f;
        acv.leg_wheel_caculate.leg_wheel_state.output_joint_torque[i] = 0;
        acv.leg_wheel_caculate.leg_wheel_state.output_wheel_torque[i] = 0;

        acv.leg_wheel_caculate.leg_wheel_state.x = 0;
        acv.leg_wheel_caculate.leg_wheel_state.x_err = 0;
        acv.leg_wheel_caculate.leg_wheel_state.x_set = 0;
        acv.leg_wheel_caculate.leg_wheel_state.w_set = 0;
        acv.chassis_follow_pid[0].Iout = 0;
        dj_motor_state[i].count = 0;
        dj_motor_state[i].dji_motor_ctrpara.current_set = 0;
        dm_motor_state[i].dm_motor_ctrpara.t_ff = 0;
        leg_wheel_turn_around.state[0] = 0;
        leg_wheel_turn_around.state[1] = 0;
    }
}

void clear_mergemode_para()
{
    ramp_init(&acv.helm_omni_state.vx_rp, 0.001f, 4.0f, -4.0f);
    ramp_init(&acv.helm_omni_state.vy_rp, 0.001f, 2.5f, -2.5f);
    for (uint8_t i = 0; i < 2; ++i)
    {
        dm_motor_state[i].dm_motor_ctrpara.pos = 0;
        dm_motor_state[i].dm_motor_ctrpara.t_ff = 0;
        dm_motor_state[i].dm_motor_ctrpara.vel = 0;
        dm_motor_state[i].dm_motor_ctrpara.kp = 0;
        dm_motor_state[i].dm_motor_ctrpara.kd = 0;

        dj_motor_state[i].dji_motor_ctrpara.current_set = 0;
        leg_wheel_turn_around.state[0] = 0;
        leg_wheel_turn_around.state[1] = 0;
    }
}

void clear_mergemode_ramp_para()
{
    float joint1_max = 5.5f;
    float joint1_min = -5.0f;
    float joint2_max = 1.5f;
    float joint2_min = -1.5f;

    for (uint8_t i = 0; i < 2; ++i)
    {
        if (i == 0)
        {
            if (-dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.pos > joint1_max)
                joint1_max = -dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.pos;
            if (-dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.pos < joint1_min)
                joint1_min = -dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.pos;
            if (-dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.pos > joint2_max)
                joint2_max = -dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.pos;
            if (-dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.pos < joint2_min)
                joint2_min = -dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.pos;
        }
        else
        {
            if (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.pos > joint1_max)
                joint1_max = dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.pos;
            if (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.pos < joint1_min)
                joint1_min = dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.pos;
            if (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.pos > joint2_max)
                joint2_max = dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.pos;
            if (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.pos < joint2_min)
                joint2_min = dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.pos;
        }

        ramp_init(&acv.helm_omni_state.joint1_rp[i], 0.001f, joint1_max, joint1_min);
        ramp_init(&acv.helm_omni_state.joint2_rp[i], 0.001f, joint2_max, joint2_min);
        acv.helm_omni_state.joint1_rp[i].out = dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.pos;
        acv.helm_omni_state.joint2_rp[i].out = dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.pos;
    }
}

float Joint_Friction_Compensation(float torque, float forward_torque)
{
    if (fabsf(torque) < 0.02f)
        torque += forward_torque * sign(torque) * fabsf(torque) / 0.02f;
    else
        torque += forward_torque * sign(torque);
    return torque;
}