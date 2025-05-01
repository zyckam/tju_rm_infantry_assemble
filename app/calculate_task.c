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
#if defined(DM_8009P_USED)

#elif defined(GO_8010_USED)

#include "unitree_motor.h"
#define L2_INIT_ANGLE_OFFSET 1.178f
#define L1_UP_LIMIT 0.2f
#define L1_LOW_LIMIT 1.57f
/*越大越往后*/
#define L1_UNIVERSE_OFFSET 0.44f

#endif

uint32_t dwt_count;
float dwt_period_calculate;
fp32 dwt_code_calculate = 0;
static uint32_t dwt_code_calculate_count = 0;

filter_user_t filter_user;
leg_wheel_turn_around_t leg_wheel_turn_around;
extern QueueHandle_t print_queue;
extern QueueHandle_t log_queue;
void calculate_task(void const *argument)
{
    ADD_PRINT("into calculate_task~\n");
    while (acv.init_state.device_online.chassis_online == 0)
    {
        vTaskDelay(10);
    }
    clear_mergemode_ramp_para();
    Butter_worth_Filter_init(&filter_user.acc_x_bw, 50, 0.001);
    Butter_worth_Filter_init(&filter_user.theta3_dot_bw[0], 20, 0.001);
    Butter_worth_Filter_init(&filter_user.theta3_dot_bw[1], 20, 0.001);
    Butter_worth_Filter_init(&filter_user.pitch_v_bw, 10, 0.001);
    Butter_worth_Filter_init(&filter_user.power_ratio_bw, 10, 0.001);
    xvEstimateKF_Init(&vaEstimateKF);
    dwt_period_calculate = DWT_GetDeltaT(&dwt_count);
    vTaskDelay(1);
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

#if defined(DM_8009P_USED)

#elif defined(GO_8010_USED)
        if (A->test_flag.restart_cali_motor == 1)
        {
            joint_motor_cali();
            A->test_flag.restart_cali_motor = 0;
        }
#endif
        break;
    case WHEEL_NORMAL_MODE:
    case SPIN_NORMAL_MODE:
        // A->test_flag.leg_output = 1;
        helm_omni_merge_calculate(A);
        break;
    case WHEEL_LEG_MODE:
    case SPIN_LEG_MODE:
    case UPSTAIR_LEG_MODE:
        A->test_flag.leg_output = 1;
        A->test_flag.wheel_output = 1;
        wheel_leg_calculate(A);

        break;
    case LIFT_LEG_MODE:
        A->test_flag.leg_output = 1;
        A->test_flag.wheel_output = 0;
        break;
    case TURN_AROUND_MODE:
        wheel_leg_turn_around();
        A->test_flag.wheel_output = 0;
        break;
    default:
        break;
    }
}

void wheel_leg_turn_around()
{
    /*1. turn the 3508 to the right position*/

    /*2. */

    for (uint8_t i = 0; i < 2; ++i)
    {
        dm_motor_state[i].dm_motor_ctrpara.pos = 0.0f;
        dj_motor_state[i].dji_motor_ctrpara.current_set = 0.0f;
#if defined(DM_8009P_USED)

        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.vel = 0.0f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.t_ff = 0.0f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.kp = 0.3f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.kd = 0.02f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.pos = 0.0f;

        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.vel = 0.0f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.t_ff = 0.0f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.kp = 0.3f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.kd = 0.02f;
        float pos_get = dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.pos;
        float pos_set = 0;

        switch (leg_wheel_turn_around.state[i])
        {
        case 0:
            leg_wheel_turn_around.joint1_pos_set[i] = pos_get;
            leg_wheel_turn_around.state[i] = 1;
            break;
        case 1:

            leg_wheel_turn_around.joint1_pos_target[i] = -3.6f;

            if (leg_wheel_turn_around.joint1_pos_set[i] > leg_wheel_turn_around.joint1_pos_target[i] + 0.05f)
            {
                leg_wheel_turn_around.joint1_pos_set[i] -= 2 * dwt_period_calculate;
                pos_set = leg_wheel_turn_around.joint1_pos_set[i];
            }
            else if (leg_wheel_turn_around.joint1_pos_set[i] < leg_wheel_turn_around.joint1_pos_target[i] - 0.05f)
            {
                leg_wheel_turn_around.joint1_pos_set[i] += 2 * dwt_period_calculate;
                pos_set = leg_wheel_turn_around.joint1_pos_set[i];
            }
            else
            {
                leg_wheel_turn_around.state[i] = 2;
            }
            break;

        case 2:
            leg_wheel_turn_around.joint1_pos_target[i] = 1.0f;

            if (leg_wheel_turn_around.joint1_pos_set[i] > leg_wheel_turn_around.joint1_pos_target[i] + 0.05f)
            {
                leg_wheel_turn_around.joint1_pos_set[i] -= 2 * dwt_period_calculate;
                pos_set = leg_wheel_turn_around.joint1_pos_set[i];
            }
            else if (leg_wheel_turn_around.joint1_pos_set[i] < leg_wheel_turn_around.joint1_pos_target[i] - 0.05f)
            {
                leg_wheel_turn_around.joint1_pos_set[i] += 2 * dwt_period_calculate;
                pos_set = leg_wheel_turn_around.joint1_pos_set[i];
            }
            else
            {
                leg_wheel_turn_around.state[i] = 3;
            }
            break;
        case 3:

            break;
        }
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.pos = pos_set;

#elif defined(GO_8010_USED)

        GO_8010_send[i * 2 + 1].W = 0;
        GO_8010_send[i * 2 + 1].T = 0;
        GO_8010_send[i * 2 + 1].Pos = -L2_INIT_ANGLE_OFFSET + 0.15f;
        GO_8010_send[i * 2 + 1].K_P = 0.3f;
        GO_8010_send[i * 2 + 1].K_W = 0.03f;

        GO_8010_send[i * 2].W = 0;
        GO_8010_send[i * 2].T = 0;
        GO_8010_send[i * 2].K_P = 0.3f;
        GO_8010_send[i * 2].K_W = 0.02f;
        float pos_get = GO_8010_recv[i * 2].Pos;
        float pos_set = 0;

        switch (leg_wheel_turn_around.state[i])
        {
        case 0:
            leg_wheel_turn_around.joint1_pos_set[i] = pos_get;
            leg_wheel_turn_around.state[i] = 1;
            break;
        case 1:

            leg_wheel_turn_around.joint1_pos_target[i] = -5.15f;

            if (leg_wheel_turn_around.joint1_pos_set[i] + L1_UNIVERSE_OFFSET > leg_wheel_turn_around.joint1_pos_target[i] + 0.05f)
            {
                leg_wheel_turn_around.joint1_pos_set[i] -= 2 * dwt_period_calculate;
                pos_set = leg_wheel_turn_around.joint1_pos_set[i];
            }
            else if (leg_wheel_turn_around.joint1_pos_set[i] + L1_UNIVERSE_OFFSET < leg_wheel_turn_around.joint1_pos_target[i] - 0.05f)
            {
                leg_wheel_turn_around.joint1_pos_set[i] += 2 * dwt_period_calculate;
                pos_set = leg_wheel_turn_around.joint1_pos_set[i];
            }
            else
            {
                leg_wheel_turn_around.state[i] = 2;
            }
            break;

        case 2:
            leg_wheel_turn_around.joint1_pos_target[i] = 1.0f;

            if (leg_wheel_turn_around.joint1_pos_set[i] + L1_UNIVERSE_OFFSET > leg_wheel_turn_around.joint1_pos_target[i] + 0.05f)
            {
                leg_wheel_turn_around.joint1_pos_set[i] -= 2 * dwt_period_calculate;
                pos_set = leg_wheel_turn_around.joint1_pos_set[i];
            }
            else if (leg_wheel_turn_around.joint1_pos_set[i] + L1_UNIVERSE_OFFSET < leg_wheel_turn_around.joint1_pos_target[i] - 0.05f)
            {
                leg_wheel_turn_around.joint1_pos_set[i] += 2 * dwt_period_calculate;
                pos_set = leg_wheel_turn_around.joint1_pos_set[i];
            }
            else
            {
                leg_wheel_turn_around.state[i] = 3;
            }
            break;
        case 3:

            break;
        }

        GO_8010_send[i * 2].Pos = pos_set;
#endif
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
    A->leg_wheel_caculate.leg_wheel_state.v = -((-A->leg_wheel_caculate.G3_x_dot[0] + dj_motor_state[0].v) +
                                                (-A->leg_wheel_caculate.G3_x_dot[1] - dj_motor_state[1].v)) /
                                              2;
    A->leg_wheel_caculate.leg_wheel_state.acc_x_bf = -Butter_worth_Filter_calc(&filter_user.acc_x_bw, (A->sensor_state.ins_accl[X] -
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
    A->leg_wheel_caculate.leg_wheel_state.v_err = -0.5f * A->leg_wheel_caculate.leg_wheel_state.vx_set - A->leg_wheel_caculate.leg_wheel_state.v_kf;
    A->leg_wheel_caculate.leg_wheel_state.x_err = A->leg_wheel_caculate.leg_wheel_state.x_set - A->leg_wheel_caculate.leg_wheel_state.x;
    VAL_LIMIT(A->leg_wheel_caculate.leg_wheel_state.x_err, -2.0f, 2.0f);
    /*向前为+*/
    A->leg_wheel_caculate.leg_wheel_state.pitch_err = 0.0153f - A->sensor_state.ins_angle[ANGLE_Y_ADDR];

    A->leg_wheel_caculate.leg_wheel_state.pitch_v_err = 0 - A->sensor_state.ins_gyro[Y];
    A->leg_wheel_caculate.leg_wheel_state.pitch_v_err_bw = Butter_worth_Filter_calc(&filter_user.pitch_v_bw, A->leg_wheel_caculate.leg_wheel_state.pitch_v_err);

    for (uint8_t i = 0; i < 2; ++i)
    { /*1.get  theta_3   leg_height  matrix_convert*/
        float theta_1;
        float theta_2;
        float theta_1_dot;
        float theta_2_dot;
#if defined(DM_8009P_USED)
        theta_1 = dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.pos;

        theta_2 = dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.pos + 1.5703f;
        theta_1_dot = dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.vel;
        theta_2_dot = dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.vel;
#elif defined(GO_8010_USED)
        theta_1 = GO_8010_recv[i * 2].Pos + L1_UNIVERSE_OFFSET;
        theta_2 = GO_8010_recv[i * 2 + 1].Pos + L2_INIT_ANGLE_OFFSET + 1.5707f;
        theta_1_dot = GO_8010_recv[i * 2].W;
        theta_2_dot = GO_8010_recv[i * 2 + 1].W;
#endif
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
            0 - A->leg_wheel_caculate.theta_3[i];
        A->leg_wheel_caculate.leg_wheel_state.alpha_v_err[i] =
            -A->leg_wheel_caculate.leg_wheel_state.pitch_v_err_bw +
            0 - A->leg_wheel_caculate.theta_3_dot_bf[i];

        A->leg_wheel_caculate.leg_wheel_state.leg_length[i] = sqrtf(L1 * L1 + L2 * L2 + 2 * L1 * L2 * (sin_theta_1 * sin_theta_1_2 + cos_theta_1 * cos_theta_1_2));
        A->leg_wheel_caculate.leg_wheel_state.leg_height[i] = A->leg_wheel_caculate.leg_wheel_state.leg_length[i] * cos_theta_3;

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

/*2. N calculate*/
#if defined(DM_8009P_USED)
        A->leg_wheel_caculate.Pn[i] = (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.tor / L1 * sin_theta_2 + dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.tor / L2 * cos_theta_1_2) *
                                          fabs(sin_theta_1_2) +
                                      cos_theta_1_2 *
                                          (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.tor / L1 * cos_theta_2 + dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.tor / L2) +
                                      3.0f;
#elif defined(GO_8010_USED)
        A->leg_wheel_caculate.Pn[i] = (GO_8010_recv[i * 2].T / L1 * sin_theta_2 + GO_8010_recv[i * 2 + 1].T / L2 * cos_theta_1_2) *
                                          fabs(sin_theta_1_2) +
                                      cos_theta_1_2 *
                                          (GO_8010_recv[i * 2].T / L1 * cos_theta_2 + GO_8010_recv[i * 2 + 1].T / L2) +
                                      3.0f;
#endif
        if (A->test_flag.no_lift_test == 0)
        {
            if (A->leg_wheel_caculate.Pn[0] < 2.4f)
            {
                A->leg_wheel_caculate.leg_wheel_state.x = 0;
                A->leg_wheel_caculate.leg_wheel_state.x_set = 0;
                A->test_flag.left_lift_off = 1;
            }
            else if (A->leg_wheel_caculate.Pn[0] > 3.7f)
            {
                A->test_flag.left_lift_off = 0;
            }

            if (A->leg_wheel_caculate.Pn[1] < 2.4f)
            {
                A->leg_wheel_caculate.leg_wheel_state.x = 0;
                A->leg_wheel_caculate.leg_wheel_state.x_set = 0;
                A->test_flag.right_lift_off = 1;
            }
            else if (A->leg_wheel_caculate.Pn[1] > 3.7f)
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
        /*3. lqr calulate*/
        /* k11-   k12-   k23+   k24+   k25-  k26-*/
        A->leg_wheel_caculate.leg_wheel_state.output_wheel_torque[i] =
            A->leg_wheel_caculate.lqr_para[0].k11 * A->leg_wheel_caculate.leg_wheel_state.x_err +
            A->leg_wheel_caculate.lqr_para[0].k12 * A->leg_wheel_caculate.leg_wheel_state.v_err +
            A->leg_wheel_caculate.lqr_para[0].k13 * A->leg_wheel_caculate.leg_wheel_state.pitch_err +
            A->leg_wheel_caculate.lqr_para[0].k14 * A->leg_wheel_caculate.leg_wheel_state.pitch_v_err_bw +
            A->leg_wheel_caculate.lqr_para[0].k15 * A->leg_wheel_caculate.leg_wheel_state.alpha_err[i] +
            A->leg_wheel_caculate.lqr_para[0].k16 * A->leg_wheel_caculate.leg_wheel_state.alpha_v_err[i] -
            A->leg_wheel_caculate.leg_wheel_state.w_set * (2 * i - 1) -
            A->leg_wheel_caculate.leg_consistant_conpensate * (2 * i - 1) +
            0;
        ;
        /* k21+   k22+   k23-   k24-   k25+  k26+*/
        A->leg_wheel_caculate.leg_wheel_state.output_joint_torque[i] =
            // A->leg_wheel_caculate.lqr_para[0].k21 * A->leg_wheel_caculate.leg_wheel_state.x_err +
            // A->leg_wheel_caculate.lqr_para[0].k22 * A->leg_wheel_caculate.leg_wheel_state.v_err +
            A->leg_wheel_caculate.lqr_para[0].k23 * A->leg_wheel_caculate.leg_wheel_state.pitch_err +
            A->leg_wheel_caculate.lqr_para[0].k24 * A->leg_wheel_caculate.leg_wheel_state.pitch_v_err_bw +
            A->leg_wheel_caculate.lqr_para[0].k25 * A->leg_wheel_caculate.leg_wheel_state.alpha_err[i] +
            A->leg_wheel_caculate.lqr_para[0].k26 * A->leg_wheel_caculate.leg_wheel_state.alpha_v_err[i] -
            0.3f * A->leg_wheel_caculate.leg_wheel_state.w_set * (2 * i - 1) +
            A->leg_wheel_caculate.leg_consistant_conpensate * (2 * i - 1) +
            0;

        if (i == 0 && A->test_flag.left_lift_off)
        {
            A->leg_wheel_caculate.leg_wheel_state.output_wheel_torque[i] =
                A->leg_wheel_caculate.lqr_para[0].k15 * A->leg_wheel_caculate.leg_wheel_state.alpha_err[i] +
                A->leg_wheel_caculate.lqr_para[0].k16 * A->leg_wheel_caculate.leg_wheel_state.alpha_v_err[i];

            A->leg_wheel_caculate.leg_wheel_state.output_joint_torque[i] =
                A->leg_wheel_caculate.lqr_para[0].k25 * A->leg_wheel_caculate.leg_wheel_state.alpha_err[i] +
                A->leg_wheel_caculate.lqr_para[0].k26 * A->leg_wheel_caculate.leg_wheel_state.alpha_v_err[i];
        }
        else if (i == 1 && A->test_flag.right_lift_off)
        {
            A->leg_wheel_caculate.leg_wheel_state.output_wheel_torque[i] =
                A->leg_wheel_caculate.lqr_para[0].k15 * A->leg_wheel_caculate.leg_wheel_state.alpha_err[i] +
                A->leg_wheel_caculate.lqr_para[0].k16 * A->leg_wheel_caculate.leg_wheel_state.alpha_v_err[i];

            A->leg_wheel_caculate.leg_wheel_state.output_joint_torque[i] =
                A->leg_wheel_caculate.lqr_para[0].k25 * A->leg_wheel_caculate.leg_wheel_state.alpha_err[i] +
                A->leg_wheel_caculate.lqr_para[0].k26 * A->leg_wheel_caculate.leg_wheel_state.alpha_v_err[i];
        }
        A->leg_wheel_caculate.Tp[i] = A->leg_wheel_caculate.leg_wheel_state.output_joint_torque[i];
        /*************************************/

        VAL_LIMIT(A->leg_wheel_caculate.Tp[i], -3.23f, 3.23f);
        VAL_LIMIT(A->leg_wheel_caculate.leg_wheel_state.output_wheel_torque[i], -7.3f, 7.3f);

        /*4. vertical calculate*/

        PID_calc(&A->leg_wheel_caculate.leg_roll_pid[0], A->sensor_state.ins_angle[ANGLE_X_ADDR], 0);
        if (fabs(A->leg_wheel_caculate.leg_roll_pid[0].error[0]) < 0.001f)
        {
            A->leg_wheel_caculate.leg_roll_pid[0].Iout = 0;
        }
        PID_calc(&A->leg_wheel_caculate.leg_vertical_pid[i], A->leg_wheel_caculate.leg_wheel_state.leg_height[i],
                 A->leg_wheel_caculate.leg_wheel_state.leg_height_set[i]
                 //  (2 * i - 1) * A->leg_wheel_caculate.leg_roll_pid[0].out
        );
        if (fabs(A->leg_wheel_caculate.leg_vertical_pid[i].error[0]) < 0.005f)
        {
            A->leg_wheel_caculate.leg_vertical_pid[i].Iout *= 0.95f;
        }
        A->leg_wheel_caculate.F[i] = A->chassis_config.chassis_para_config->chassis_weight + A->leg_wheel_caculate.leg_vertical_pid[i].out;
        /*************************************/
        VAL_LIMIT(A->leg_wheel_caculate.F[i], -50.25f, 50.25f);

        /*5. calulate VMC*/
        A->leg_wheel_caculate.T1[i] = A->leg_wheel_caculate.matrix_convert[i][0] * A->leg_wheel_caculate.F[i] + A->leg_wheel_caculate.matrix_convert[i][1] * A->leg_wheel_caculate.Tp[i];
        A->leg_wheel_caculate.T2[i] = A->leg_wheel_caculate.matrix_convert[i][2] * A->leg_wheel_caculate.F[i] + A->leg_wheel_caculate.matrix_convert[i][3] * A->leg_wheel_caculate.Tp[i];

/*6. output and limit */
#if defined(DM_8009P_USED)
        {
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.pos = 0.0f;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.vel = 0.0f;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.kp = 0.0f;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.kd = 0.0f;
        }
        /*L2关节机械结构要求不能超过限位*/
        {
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.pos = 0.0f;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.vel = 0.0f;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.kp = 0.0f;
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.kd = 0.0f;
        }

#elif defined(GO_8010_USED)
        {
            GO_8010_send[i * 2].Pos = 0.0f;
            GO_8010_send[i * 2].K_P = 0.0f;
            GO_8010_send[i * 2].K_W = 0.0f;
        }
        /*L2关节机械结构要求不能超过限位*/
        {
            GO_8010_send[i * 2 + 1].Pos = 0.0f;
            GO_8010_send[i * 2 + 1].K_P = 0.0f;
            GO_8010_send[i * 2 + 1].K_W = 0.0f;
        }
        VAL_LIMIT(GO_8010_send[i * 2].K_W, 0, 0.5f);
        VAL_LIMIT(GO_8010_send[i * 2 + 1].K_W, 0, 0.5f);
#endif
        if (A->test_flag.leg_output == 1)
        {
#if defined(DM_8009P_USED)

            if (A->leg_wheel_caculate.theta_1[i] > -0.4f)
                dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.t_ff = A->chassis_config.chassis_para_config->joint1_3_forward_torque * (A->leg_wheel_caculate.theta_1[i] * 2.5f + 1.0f) +
                                                                                     Joint_Friction_Compensation(A->leg_wheel_caculate.T1[i], 0.005f);
            else
                dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.t_ff = Joint_Friction_Compensation(A->leg_wheel_caculate.T1[i], 0.005f);
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.t_ff = Joint_Friction_Compensation(A->leg_wheel_caculate.T2[i], 0.008f);
#elif defined(GO_8010_USED)
            if (A->leg_wheel_caculate.theta_1[i] > -0.4f)
                GO_8010_send[2 * i].T = A->chassis_config.chassis_para_config->joint1_3_forward_torque * (A->leg_wheel_caculate.theta_1[i] * 2.5f + 1.0f) +
                                        Joint_Friction_Compensation(A->leg_wheel_caculate.T1[i], 0.005f);
            else
                GO_8010_send[2 * i].T = Joint_Friction_Compensation(A->leg_wheel_caculate.T1[i], 0.005f);
            GO_8010_send[2 * i + 1].T = Joint_Friction_Compensation(A->leg_wheel_caculate.T2[i], 0.008f);
#endif
        }
        if (A->test_flag.wheel_output == 1)
        {
            dm_motor_state[i].dm_motor_ctrpara.t_ff = circle_PID_calc(&A->helm_omni_state.helm_angle_pid[i],
                                                                      dm_motor_state[i].dm_motor_feedback.pos,
                                                                      0);
            if (i == 0)
            {
                dj_motor_state[i].dji_motor_ctrpara.current_set = -Joint_Friction_Compensation(A->leg_wheel_caculate.leg_wheel_state.output_wheel_torque[i], 0.003f) *
                                                                  REAL_T_TO_REAL_I * REAL_I_TO_CURRENT_SET;
            }
            else
            {
                dj_motor_state[i].dji_motor_ctrpara.current_set = Joint_Friction_Compensation(A->leg_wheel_caculate.leg_wheel_state.output_wheel_torque[i], 0.003f) *
                                                                  REAL_T_TO_REAL_I * REAL_I_TO_CURRENT_SET;
            }
            VAL_LIMIT(dj_motor_state[i].dji_motor_ctrpara.current_set, -16000, 16000);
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

    for (uint8_t i = 0; i < 2; i++)
    {
        // if (i == 1)
        // {
#if defined(DM_8009P_USED)
        float dead_zone = 0.04f;

        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.vel = 0.0f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.t_ff = 0.0f;

        if (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.pos > 0.6f + dead_zone)
        {
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.pos = ramp_calc(&H->joint2_rp[i], -1.0f);
        }
        else if (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.pos < 0.6f - dead_zone)
        {
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.pos = ramp_calc(&H->joint2_rp[i], 1.0f);
        }
        else
        {
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.pos = ramp_calc(&H->joint2_rp[i], 0.0f);
        }
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.kp = 1.0f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_ctrpara.kd = 0.05f;

        //
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.vel = 0.0f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.t_ff = 0.0f;

        if (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.pos > 1.0f + dead_zone)
        {
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.pos = ramp_calc(&H->joint2_rp[i], -1.0f);
        }
        else if (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.pos < 1.0f - dead_zone)
        {
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.pos = ramp_calc(&H->joint2_rp[i], 1.0f);
        }
        else
        {
            dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.pos = ramp_calc(&H->joint2_rp[i], 0.0f);
        }
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.kp = 1.0f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_ctrpara.kd = 0.05f;

#elif defined(GO_8010_USED)
        GO_8010_send[i * 2 + 1].W = 0;
        GO_8010_send[i * 2 + 1].T = -0.0f;
        if (GO_8010_recv[i * 2 + 1].Pos > -L2_INIT_ANGLE_OFFSET + 0.89f + 0.04f)
        {
            GO_8010_send[i * 2 + 1].Pos = ramp_calc(&H->joint2_rp[i], -1.0f);
        }
        else if (GO_8010_recv[i * 2 + 1].Pos < -L2_INIT_ANGLE_OFFSET + 0.89f - 0.04f)
        {
            GO_8010_send[i * 2 + 1].Pos = ramp_calc(&H->joint2_rp[i], 1.0f);
        }
        else
        {
            GO_8010_send[i * 2 + 1].Pos = ramp_calc(&H->joint2_rp[i], 0.0f);
            // H->joint2_rp[i].out =
        }
        GO_8010_send[i * 2 + 1].K_P = 2.0f;
        GO_8010_send[i * 2 + 1].K_W = 0.05f;

        GO_8010_send[i * 2].W = 0;
        GO_8010_send[i * 2].T = -0.0f;
        if (GO_8010_recv[i * 2].Pos > -L1_UNIVERSE_OFFSET + 0.04f)
        {
            GO_8010_send[i * 2].Pos = ramp_calc(&H->joint1_rp[i], -1.0f);
        }
        else if (GO_8010_recv[i * 2].Pos < -L1_UNIVERSE_OFFSET - 0.04f)
        {
            GO_8010_send[i * 2].Pos = ramp_calc(&H->joint1_rp[i], 1.0f);
        }
        else
        {
            GO_8010_send[i * 2].Pos = ramp_calc(&H->joint1_rp[i], 0.0f);
        }

        GO_8010_send[i * 2].K_P = 2.0f;
        GO_8010_send[i * 2].K_W = 0.05f;
#endif
        // }
        float wheel_vx_set = 0;
        if (fabs(H->vx_set) < 0.01f && fabs(H->vy_set) > 0.01f && fabs(H->w_set) < 0.4f)
        {
            wheel_vx_set = H->vx_set;
        }
        else
        {
            wheel_vx_set = H->vx_set - (2 * i - 1) * H->w_set;
            // wheel_vx_set = H->vx_set;
        }
        float wheel_vy_set = H->vy_set;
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

        if (fabs(H->vx_set) < 0.01f && fabs(H->vy_set) > 0.01f)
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

        if (fabs(H->vx_set) < 0.01f && fabs(H->vy_set) < 0.01f && fabs(H->w_set) < 0.1f)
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

        H->output_wheel_current[i] = PID_calc(&H->wheel_speed_pid[i], dj_motor_state[i].v, H->wheel_speed_set[i]);

        H->output_helm_torque[i] = PID_calc(&H->helm_angle_pid[i],
                                            dm_motor_state[i].dm_motor_feedback.pos,
                                            dm_motor_state[i].dm_motor_ctrpara.pos);

        /*output*/
        // dm_motor_state[i].dm_motor_ctrpara.t_ff = H->output_helm_torque[i];
        dj_motor_state[i].dji_motor_ctrpara.current_set = H->output_wheel_current[i];
    }
}

void clear_legwheelmode_para()
{
    acv.test_flag.leg_output = 0;
    acv.test_flag.wheel_output = 0;
    acv.test_flag.turn_around = 0;

    for (uint8_t i = 0; i < 4; ++i)
    {
#if defined(DM_8009P_USED)
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i].dm_motor_ctrpara.vel = 0.0f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i].dm_motor_ctrpara.t_ff = 0.0f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i].dm_motor_ctrpara.pos = 0.0f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i].dm_motor_ctrpara.kp = 0.0f;
        dm_motor_state[DM_JOINT_MOTOR_INDEX + i].dm_motor_ctrpara.kd = 0.0f;
#elif defined(GO_8010_USED)
        GO_8010_send[i].T = 0;
        GO_8010_send[i].W = 0;
        GO_8010_send[i].Pos = 0;
        GO_8010_send[i].K_P = 0;
        GO_8010_send[i].K_W = 0.04f;
#endif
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
#if defined(DM_8009P_USED)
    float joint1_max = 1.5f;
    float joint1_min = -0.8;
    float joint2_max = 1.5f;
    float joint2_min = -0.1f;
#elif defined(GO_8010_USED)
    float joint1_max = -L1_UNIVERSE_OFFSET + L1_LOW_LIMIT;
    float joint1_min = -L1_UNIVERSE_OFFSET - 0.4f;
    float joint2_max = 0.0f;
    float joint2_min = -L2_INIT_ANGLE_OFFSET + 0.55f;
#endif
    for (uint8_t i = 0; i < 2; ++i)
    {
#if defined(DM_8009P_USED)
        if (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.pos > joint1_max)
            joint1_max = dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.pos;
        if (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.pos < joint1_min)
            joint1_min = dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.pos;
        if (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.pos > joint2_max)
            joint2_max = dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.pos;
        if (dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.pos < joint2_min)
            joint2_min = dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.pos;

        ramp_init(&acv.helm_omni_state.joint1_rp[i], 0.001f, joint1_max, joint1_min);
        ramp_init(&acv.helm_omni_state.joint2_rp[i], 0.001f, joint2_max, joint2_min);
        acv.helm_omni_state.joint1_rp[i].out = dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2].dm_motor_feedback.pos;
        acv.helm_omni_state.joint2_rp[i].out = dm_motor_state[DM_JOINT_MOTOR_INDEX + i * 2 + 1].dm_motor_feedback.pos;
#elif defined(GO_8010_USED)
        if (GO_8010_recv[i * 2].Pos > joint1_max)
            joint1_max = GO_8010_recv[i * 2].Pos;
        if (GO_8010_recv[i * 2].Pos < joint1_min)
            joint1_min = GO_8010_recv[i * 2].Pos;
        if (GO_8010_recv[i * 2 + 1].Pos > joint2_max)
            joint2_max = GO_8010_recv[i * 2 + 1].Pos;
        if (GO_8010_recv[i * 2 + 1].Pos < joint2_min)
            joint2_min = GO_8010_recv[i * 2 + 1].Pos;

        ramp_init(&acv.helm_omni_state.joint1_rp[i], 0.001f, joint1_max, joint1_min);
        ramp_init(&acv.helm_omni_state.joint2_rp[i], 0.001f, joint2_max, joint2_min);
        acv.helm_omni_state.joint1_rp[i].out = GO_8010_recv[i * 2].Pos;
        acv.helm_omni_state.joint2_rp[i].out = GO_8010_recv[i * 2 + 1].Pos;
#endif
    }
}