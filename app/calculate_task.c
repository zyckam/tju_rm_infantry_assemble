/*
calculate task code there
*/
#include "calculate_task.h"
#include "main_task.h"
#include "arm_math.h"
#include "math.h"
#include "unitree_motor.h"
#include "dji_motor.h"
#include "dm_motor.h"
#include "bsp_dwt.h"
#include "user_lib.h"

#define L2_INIT_ANGLE_OFFSET 1.5708f
#define L12_UNIVERSE_OFFSET 1.57f
uint32_t dwt_count;
float dwt_period;
extern MotorData_t GO_8010_recv[4];
void calculate_task(void const *argument)
{

    while (acv.init_state.device_online.chassis_online == 0)
    {
        vTaskDelay(1);
    }

    uint32_t system_clock_calculate = osKernelSysTick();
    while (1)
    {
        taskENTER_CRITICAL();
        dwt_period = DWT_GetDeltaT(&dwt_count);
        assemble_calculate_loop(&acv);
        taskEXIT_CRITICAL();
        vTaskDelayUntil(&system_clock_calculate, 1);
        vTaskDelay(1);
    }
}
void assemble_calculate_loop(assemble_chassis_t *A)
{
    switch (A->rc_mode)
    {
    case NO_CURRENT_MODE:
        A->test_flag.leg_output = 0;
        for (uint8_t i = 0; i < 2; ++i)
        {
            A->helm_omni_state.output_wheel_current[i] = 0;
            A->leg_wheel_caculate.T1[i] = 0.0f;
            A->leg_wheel_caculate.T2[i] = 0.0f;
            A->leg_wheel_caculate.F[i] = 0.0f;
            A->leg_wheel_caculate.leg_wheel_state.output_joint_torque[i] = 0;
            A->leg_wheel_caculate.leg_wheel_state.output_wheel_torque[i] = 0;
            A->leg_wheel_caculate.leg_wheel_state.x = 0;
            dj_motor_state[i].count = 0;
            dj_motor_state[i].dji_motor_ctrpara.current_set = 0;
            dm_motor_state[i].dm_motor_ctrpara.t_ff = 0;
        }
        for (uint8_t i = 0; i < 4; ++i)
        {
            GO_8010_send[i].T = 0;
            GO_8010_send[i].W = 0;
            GO_8010_send[i].Pos = 0;
            GO_8010_send[i].K_P = 0;
            GO_8010_send[i].K_W = 0;
        }

        break;
    case WHEEL_NORMAL_MODE:
    case SPIN_NORMAL_MODE:
        A->test_flag.leg_output = 1;
        helm_omni_merge_calculate(A);
        break;
    case WHEEL_LEG_MODE:
    case SPIN_LEG_MODE:
    case UPSTAIR_LEG_MODE:
        A->test_flag.leg_output = 1;
        wheel_leg_calculate(A);

        break;
    case LIFT_LEG_MODE:
        A->test_flag.leg_output = 1;
        break;
    default:
        break;
    }
}

void leg_position_control(assemble_chassis_t *A)
{
}
void wheel_leg_calculate(assemble_chassis_t *A)
{

    float L1 = A->chassis_config.chassis_para_config->leg_l1_length;
    float L2 = A->chassis_config.chassis_para_config->leg_l2_length;
    A->leg_wheel_caculate.leg_wheel_state.v = -((A->leg_wheel_caculate.G3_x_dot[0] + dj_motor_state[0].v) +
                                                (A->leg_wheel_caculate.G3_x_dot[1] + dj_motor_state[1].v)) /
                                              2;
    A->leg_wheel_caculate.leg_wheel_state.x += A->leg_wheel_caculate.leg_wheel_state.v * dwt_period;
    A->leg_wheel_caculate.leg_wheel_state.x_set += A->leg_wheel_caculate.leg_wheel_state.vx_set * dwt_period;
    A->leg_wheel_caculate.leg_wheel_state.v_err = A->leg_wheel_caculate.leg_wheel_state.vx_set - A->leg_wheel_caculate.leg_wheel_state.v;
    A->leg_wheel_caculate.leg_wheel_state.x_err = A->leg_wheel_caculate.leg_wheel_state.x_set - A->leg_wheel_caculate.leg_wheel_state.x;
    VAL_LIMIT(A->leg_wheel_caculate.leg_wheel_state.x_err, -2.0F, 2.0f);
    /*向前为+*/
    A->leg_wheel_caculate.leg_wheel_state.pitch_err = 0 - A->sensor_state.ins_angle[ANGLE_Y_ADDR];
    A->leg_wheel_caculate.leg_wheel_state.pitch_v_err = 0 - A->sensor_state.ins_gyro[ANGLE_Y_ADDR];
    for (uint8_t i = 0; i < 2; ++i)
    { /*1.get  theta_3   leg_height  matrix_convert*/
        float theta_1;
        float theta_2;
        float theta_1_dot;
        float theta_2_dot;
        if (i < 1)
        {
            theta_1 = -GO_8010_recv[GO1_LEFT_1 + i * 2].Pos + L12_UNIVERSE_OFFSET;
            theta_2 = GO_8010_recv[GO1_LEFT_2 + i * 2].Pos + L2_INIT_ANGLE_OFFSET + L12_UNIVERSE_OFFSET;
            theta_1_dot = -GO_8010_recv[GO1_LEFT_1 + i * 2].W;
            theta_2_dot = GO_8010_recv[GO1_LEFT_2 + i * 2].W;
        }
        else
        {
            theta_1 = GO_8010_recv[GO1_LEFT_1 + i * 2].Pos + L12_UNIVERSE_OFFSET;
            theta_2 = GO_8010_recv[GO1_LEFT_2 + i * 2].Pos + L2_INIT_ANGLE_OFFSET + L12_UNIVERSE_OFFSET;
            theta_1_dot = GO_8010_recv[GO1_LEFT_1 + i * 2].W;
            theta_2_dot = GO_8010_recv[GO1_LEFT_2 + i * 2].W;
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
        if (dwt_period != 0)
            A->leg_wheel_caculate.theta_3_dot[i] = (theta_3 - A->leg_wheel_caculate.theta_3_last[i]) / dwt_period;
        A->leg_wheel_caculate.theta_3_last[i] = A->leg_wheel_caculate.theta_3[i];
        float sin_theta_3 = arm_sin_f32(theta_3);
        float cos_theta_3 = arm_cos_f32(theta_3);

        A->leg_wheel_caculate.leg_wheel_state.alpha_err[i] = A->sensor_state.ins_angle[ANGLE_Y_ADDR] + A->leg_wheel_caculate.theta_3[i];
        A->leg_wheel_caculate.leg_wheel_state.alpha_v_err[i] = A->sensor_state.ins_gyro[Y] + A->leg_wheel_caculate.theta_3_dot[i];

        A->leg_wheel_caculate.leg_wheel_state.leg_length[i] = sqrtf(L1 * L1 + L2 * L2 + 2 * L1 * L2 * (sin_theta_1 * sin_theta_1_2 + cos_theta_1 * cos_theta_1_2));
        A->leg_wheel_caculate.leg_wheel_state.leg_height[i] = A->leg_wheel_caculate.leg_wheel_state.leg_length[i] * cos_theta_3;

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
        /*2. lqr calulate*/

        // A->leg_wheel_caculate.leg_wheel_state.output_wheel_torque[i] =
        //     A->leg_wheel_caculate.lqr_para[0].k11 * A->leg_wheel_caculate.leg_wheel_state.x_err +
        //     A->leg_wheel_caculate.lqr_para[0].k12 * A->leg_wheel_caculate.leg_wheel_state.v_err +
        //     A->leg_wheel_caculate.lqr_para[0].k13 * A->leg_wheel_caculate.leg_wheel_state.pitch_err +
        //     A->leg_wheel_caculate.lqr_para[0].k14 * A->leg_wheel_caculate.leg_wheel_state.pitch_v_err +
        //     A->leg_wheel_caculate.lqr_para[0].k15 * A->leg_wheel_caculate.leg_wheel_state.alpha_err[i] +
        //     A->leg_wheel_caculate.lqr_para[0].k16 * A->leg_wheel_caculate.leg_wheel_state.alpha_v_err[i] +
        //     A->leg_wheel_caculate.leg_wheel_state.w_set;
        /* k21+   k22+   k23-   k24-   */
        // A->leg_wheel_caculate.leg_wheel_state.output_joint_torque[i] =
        //     A->leg_wheel_caculate.lqr_para[0].k21 * A->leg_wheel_caculate.leg_wheel_state.x_err +
        //     A->leg_wheel_caculate.lqr_para[0].k22 * A->leg_wheel_caculate.leg_wheel_state.v_err +
        //     A->leg_wheel_caculate.lqr_para[0].k23 * A->leg_wheel_caculate.leg_wheel_state.pitch_err +
        //     A->leg_wheel_caculate.lqr_para[0].k24 * A->leg_wheel_caculate.leg_wheel_state.pitch_v_err +
        //     A->leg_wheel_caculate.lqr_para[0].k25 * A->leg_wheel_caculate.leg_wheel_state.alpha_err[i] +
        //     A->leg_wheel_caculate.lqr_para[0].k26 * A->leg_wheel_caculate.leg_wheel_state.alpha_v_err[i] -
        //     A->leg_wheel_caculate.leg_wheel_state.w_set;
        // A->leg_wheel_caculate.Tp[i] = A->leg_wheel_caculate.leg_wheel_state.output_joint_torque[i];
        // /*************************************/
        // A->leg_wheel_caculate.Tp[i] = 0;
        VAL_LIMIT(A->leg_wheel_caculate.Tp[i], -0.7f, 0.7f);
        /*3. vertical calculate*/

        PID_calc(&A->leg_wheel_caculate.leg_roll_pid[0], A->sensor_state.ins_angle[ANGLE_X_ADDR], 0);
        PID_calc(&A->leg_wheel_caculate.leg_vertical_pid[i], A->leg_wheel_caculate.leg_wheel_state.leg_height[i], A->leg_wheel_caculate.leg_wheel_state.leg_height_set[i] + A->leg_wheel_caculate.leg_roll_pid[0].out);
        A->leg_wheel_caculate.F[i] = A->chassis_config.chassis_para_config->chassis_weight + A->leg_wheel_caculate.leg_vertical_pid[i].out;
        /*************************************/
        VAL_LIMIT(A->leg_wheel_caculate.F[i], -10.25f, 10.25f);

        /*4. calulate VMC*/
        A->leg_wheel_caculate.T1[i] = A->leg_wheel_caculate.matrix_convert[i][0] * A->leg_wheel_caculate.F[i] + A->leg_wheel_caculate.matrix_convert[i][1] * A->leg_wheel_caculate.Tp[i];
        A->leg_wheel_caculate.T2[i] = A->leg_wheel_caculate.matrix_convert[i][2] * A->leg_wheel_caculate.F[i] + A->leg_wheel_caculate.matrix_convert[i][3] * A->leg_wheel_caculate.Tp[i];
    }

    if (GO_8010_recv[2].Pos < -L12_UNIVERSE_OFFSET * 1.3f)
    {
        GO_8010_send[2].Pos = -L12_UNIVERSE_OFFSET * 1.3f;
        GO_8010_send[2].K_P = 0.15f;
        GO_8010_send[2].K_W = fabs(GO_8010_recv[2].Pos + L12_UNIVERSE_OFFSET * 1.3f) * 0.6f;
    }
    else if (GO_8010_recv[2].Pos > 0)
    {
        GO_8010_send[2].Pos = 0;
        GO_8010_send[2].K_P = 0.15f;
        GO_8010_send[2].K_W = fabs(GO_8010_recv[2].Pos - 0) * 0.6f;
    }
    else
    {
        GO_8010_send[2].Pos = 0.0f;
        GO_8010_send[2].K_P = 0.0f;
        GO_8010_send[2].K_W = 0.003f;
    }
    /*L2关节机械结构要求不能超过限位*/
    if (GO_8010_recv[3].Pos < -L2_INIT_ANGLE_OFFSET)
    {
        GO_8010_send[3].Pos = -L2_INIT_ANGLE_OFFSET;
        GO_8010_send[3].K_P = 0.15f;
        GO_8010_send[3].K_W = fabs(GO_8010_recv[3].Pos + L2_INIT_ANGLE_OFFSET) * 0.6f;
    }
    else
    {
        GO_8010_send[3].Pos = 0.0f;
        GO_8010_send[3].K_P = 0.0f;
        GO_8010_send[3].K_W = 0.011f;
    }

    VAL_LIMIT(GO_8010_send[3].K_W, 0, 0.5f);

    if (A->test_flag.leg_output == 1)
    {
        // GO_8010_send[0].T = -A->leg_wheel_caculate.T1[0];
        // GO_8010_send[1].T = A->leg_wheel_caculate.T2[0];
        if (A->leg_wheel_caculate.theta_1[1] > 0.0f)
            GO_8010_send[2].T = A->chassis_config.chassis_para_config->joint1_3_forward_torque * (A->leg_wheel_caculate.theta_1[1] * 0.85f - 0.0f) + GO1_Friction_Compensation(&GO_8010_recv[2], A->leg_wheel_caculate.T1[1]);
        else
            GO_8010_send[2].T = GO1_Friction_Compensation(&GO_8010_recv[2], A->leg_wheel_caculate.T1[1]);
        GO_8010_send[3].T = GO1_Friction_Compensation(&GO_8010_recv[3], A->leg_wheel_caculate.T2[1]);
    }
    A->leg_wheel_caculate.leg_wheel_state.chassis_height = (A->leg_wheel_caculate.leg_wheel_state.leg_length[0] + A->leg_wheel_caculate.leg_wheel_state.leg_length[1]) / 2;
}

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

    float cnd_s_angle_set = atanf(H->vy_set / H->vx_set); // clockwise is +
    if (H->vx_set < 0)
        cnd_s_angle_set += 3.1415926f;
    else if (H->vy_set < 0 && H->vx_set > 0)
        cnd_s_angle_set += 6.283184f;
    for (uint8_t i = 0; i < 2; i++)
    {
        H->helm_angle[i] = dm_motor_state[i].dm_motor_feedback.pos;
        H->helm_angle_set[i] = cnd_s_angle_set + H->chassis_angle; // chassis angle anticlockwise is +

        dm_motor_state[i].dm_motor_ctrpara.pos = H->helm_angle_set[i];

        H->wheel_speed_set[i] = H->vx_set * arm_cos_f32(H->helm_angle_set[i]) + H->vy_set * arm_sin_f32(H->helm_angle_set[i]) + (2 * i - 1) * H->w_set;

        if (rad_format(dm_motor_state[i].dm_motor_ctrpara.pos - dm_motor_state[i].dm_motor_feedback.pos) > 3.14159f)
        {
            H->helm_angle_set[i] = -H->helm_angle_set[i];
            H->wheel_speed_set[i] = -H->wheel_speed_set[i];
            dm_motor_state[i].dm_motor_ctrpara.pos -= 3.14159f;
        }
        else if (rad_format(dm_motor_state[i].dm_motor_ctrpara.pos - dm_motor_state[i].dm_motor_feedback.pos) < -3.14159f)
        {
            H->helm_angle_set[i] = -H->helm_angle_set[i];
            H->wheel_speed_set[i] = -H->wheel_speed_set[i];
            dm_motor_state[i].dm_motor_ctrpara.pos += 3.14159f;
        }

        H->wheel_degrade_gain[i] = 1 - fabs(dm_motor_state[i].dm_motor_ctrpara.pos - dm_motor_state[i].dm_motor_feedback.pos);
        if (H->wheel_degrade_gain[i] < 0.4f)
        {
            H->wheel_degrade_gain[i] = 0.4f;
        }
        H->wheel_speed_set[i] *= H->wheel_degrade_gain[i];

        H->output_wheel_current[i] = PID_calc(&H->wheel_speed_pid[i], dj_motor_state[i].v, H->wheel_speed_set[i]);

        H->output_helm_torque[i] = circle_PID_calc(&H->helm_angle_pid[i],
                                                   dm_motor_state[i].dm_motor_feedback.pos,
                                                   dm_motor_state[i].dm_motor_ctrpara.pos);

        /*output*/
        dm_motor_state[i].dm_motor_ctrpara.t_ff = H->output_helm_torque[i];
        dj_motor_state[i].dji_motor_ctrpara.current_set = H->output_wheel_current[i];
    }
}