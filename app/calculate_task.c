/*
calculate task code there
*/
#include "calculate_task.h"
#include "main_task.h"
#include "arm_math.h"
#include "math.h"
#include "unitree_motor.h"
extern MotorData_t GO_8010_recv[4];
void calculate_task(void const *argument)
{
    uint32_t system_clock = osKernelSysTick();
    while (1)
    {
        taskENTER_CRITICAL();
        assemble_calculate_loop(&acv);
        taskEXIT_CRITICAL();
        vTaskDelayUntil(&system_clock, 1);
    }
}
void assemble_calculate_loop(assemble_chassis_t *A)
{
    switch (A->rc_mode)
    {
    case MODE1:
        break;
    case MODE2:
        helm_omni_merge_calculate(A);
        break;
    case MODE3:
        break;
    case MODE4:
        wheel_leg_calculate(A);
        break;
    case MODE5:
        break;
    case MODE6:
        break;
    case MODE7:
        break;
    default:
        break;
    }
}

void leg_roll_calculate(assemble_chassis_t *A)
{
}

void leg_position_control(assemble_chassis_t *A)
{
}
void wheel_leg_calculate(assemble_chassis_t *A)
{
    float L1 = A->chassis_config.chassis_para_config->leg_l1_length;
    float L2 = A->chassis_config.chassis_para_config->leg_l2_length;

    for (uint8_t i = 0; i < 2; ++i)
    { /*1.get  theta_3   leg_height  matrix_convert*/
        float theta_1 = GO_8010_recv[GO1_LEFT_1 + i * 2].Pos;
        float theta_2 = GO_8010_recv[GO1_LEFT_2 + i * 2].Pos;
        float sin_theta_1 = arm_sin_f32(theta_1);
        float cos_theta_1 = arm_cos_f32(theta_1);
        float sin_theta_2 = arm_sin_f32(theta_2);
        float cos_theta_2 = arm_cos_f32(theta_2);
        float sin_theta_1_2 = arm_sin_f32(theta_1 + theta_2);
        float cos_theta_1_2 = arm_cos_f32(theta_1 + theta_2);
        A->leg_caculate[i].G3_x = cos_theta_1 * L1 + cos_theta_1_2 * L2;
        A->leg_caculate[i].G3_y = sin_theta_1 * L1 + sin_theta_1_2 * L2;

        A->leg_caculate[i].theta_1 = theta_1;
        A->leg_caculate[i].theta_2 = theta_2;
        float temp_1 = sin_theta_1 * L1 + cos_theta_1_2 * L2;
        if (temp_1 != 0)
        {
            A->leg_caculate[i].theta_3 = atanf((sin_theta_1 * L1 + sin_theta_1_2 * L2) / temp_1);
        }
        float theta_3 = A->leg_caculate[i].theta_3;
        float sin_theta_3 = arm_sin_f32(theta_3);
        float cos_theta_3 = arm_cos_f32(theta_3);

        A->leg_caculate[i].leg_state.leg_length = sqrtf(L1 * L1 + L2 * L2 + 2 * L1 * L2 * (sin_theta_1 * sin_theta_1_2 + cos_theta_1 * cos_theta_1_2));
        A->leg_caculate[i].leg_state.leg_height = A->leg_caculate[i].leg_state.leg_length * cos_theta_3;

        A->leg_caculate[i].matrix_convert[0] = (-L1 * sin_theta_1 - L2 * sin_theta_1_2) * sin_theta_3 + (L1 * cos_theta_1 + L2 * cos_theta_1_2) * cos_theta_3;
        A->leg_caculate[i].matrix_convert[1] = (-L1 * sin_theta_1 - L2 * sin_theta_1_2) * cos_theta_3 - (L1 * cos_theta_1 + L2 * cos_theta_1_2) * sin_theta_3;
        if (A->leg_caculate[i].leg_state.leg_length != 0)
        {
            A->leg_caculate[i].matrix_convert[1] /= A->leg_caculate[i].leg_state.leg_length;
        }
        A->leg_caculate[i].matrix_convert[2] = -L2 * sin_theta_1_2 * sin_theta_3 + L2 * cos_theta_1_2 * cos_theta_3;
        A->leg_caculate[i].matrix_convert[3] = -L2 * sin_theta_1_2 * cos_theta_3 - L2 * cos_theta_1_2 * sin_theta_3;
        if (A->leg_caculate[i].leg_state.leg_length != 0)
        {
            A->leg_caculate[i].matrix_convert[3] /= A->leg_caculate[i].leg_state.leg_length;
        }
        /*2. lqr calulate*/
        A->leg_caculate[i].lqr_state.output_wheel_torque =
            A->leg_caculate[i].lqr_para->k11 * A->leg_caculate[i].lqr_state.x_err +
            A->leg_caculate[i].lqr_para->k12 * A->leg_caculate[i].lqr_state.v_err +
            A->leg_caculate[i].lqr_para->k13 * A->leg_caculate[i].lqr_state.pitch_err +
            A->leg_caculate[i].lqr_para->k14 * A->leg_caculate[i].lqr_state.pitch_v_err +
            A->leg_caculate[i].lqr_para->k15 * A->leg_caculate[i].lqr_state.alpha_err +
            A->leg_caculate[i].lqr_para->k16 * A->leg_caculate[i].lqr_state.alpha_v_err;

        A->leg_caculate[i].lqr_state.output_joint_torque =
            A->leg_caculate[i].lqr_para->k21 * A->leg_caculate[i].lqr_state.x_err +
            A->leg_caculate[i].lqr_para->k22 * A->leg_caculate[i].lqr_state.v_err +
            A->leg_caculate[i].lqr_para->k23 * A->leg_caculate[i].lqr_state.pitch_err +
            A->leg_caculate[i].lqr_para->k24 * A->leg_caculate[i].lqr_state.pitch_v_err +
            A->leg_caculate[i].lqr_para->k25 * A->leg_caculate[i].lqr_state.alpha_err +
            A->leg_caculate[i].lqr_para->k26 * A->leg_caculate[i].lqr_state.alpha_v_err;
        A->leg_caculate[i].Tp = A->leg_caculate[i].lqr_state.output_joint_torque;
        /*3. vertical calculate*/
        PID_calc(&A->leg_caculate[0].leg_roll_pid, A->sensor_state.ins_angle[ROLL_ADDR], 0);
        PID_calc(&A->leg_caculate[i].leg_vertical_pid, A->leg_caculate[i].leg_state.leg_height, A->leg_caculate[i].leg_state.leg_height_set + A->leg_caculate[0].leg_roll_pid->out);
        A->leg_caculate[i].F = A->chassis_config.chassis_para_config->chassis_weight + A->leg_caculate[i].leg_vertical_pid->out;
        /*4. calulate VMC*/
        A->leg_caculate[i].T1 = A->leg_caculate[i].matrix_convert[0] * A->leg_caculate[i].F + A->leg_caculate[i].matrix_convert[1] * A->leg_caculate[i].Tp;
        A->leg_caculate[i].T2 = A->leg_caculate[i].matrix_convert[2] * A->leg_caculate[i].F + A->leg_caculate[i].matrix_convert[3] * A->leg_caculate[i].Tp;
    }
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
    float cnd_s_angle_set = atanf(H->vy_set / H->vx_set);

    for (uint8_t i = 0; i < 2; i++)
    {
        H->helm_angle_set[i] = cnd_s_angle_set + H->chassis_angle;
        H->wheel_degrade_gain[i] = 1 - fabs(H->helm_angle_set[i] - H->helm_angle[i]);
        if (H->wheel_degrade_gain[i] < 0.4f)
        {
            H->wheel_degrade_gain[i] = 0.4f;
        }
    }
    H->wheel_speed_set[0] = H->vx_set * arm_cos_f32(H->helm_angle_set[0]) + H->vy_set * arm_sin_f32(H->helm_angle_set[0]) + H->w_set;
    H->wheel_speed_set[1] = H->vx_set * arm_cos_f32(H->helm_angle_set[1]) + H->vy_set * arm_sin_f32(H->helm_angle_set[1]) - H->w_set;

    H->wheel_speed_set[0] *= H->wheel_degrade_gain[0];
    H->wheel_speed_set[1] *= H->wheel_degrade_gain[1];
}