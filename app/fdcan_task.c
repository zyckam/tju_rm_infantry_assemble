/*
‰∏ªË?ÅÊòØfdcanÁ∫ø‰∏äÁöÑÁîµÊú∫Âíå‰º†ÊÑüÂô?Ôºå‰ª•ÂèäÈ?ùÂ?ñÁöÑrs485ÁîµÊú∫
*/

#include "fdcan_task.h"
#include "tof_sense.h"
#include "bsp_fdcan.h"
#include "main_task.h"
#include "string.h"
#include "unitree_motor.h"
#include "bsp_dwt.h"
#include "dm_motor.h"
#include "dji_motor.h"
#include "unitree_motor.h"
#include "main_task.h"
#include "power_control.h"
#include "cap_msg.h"
#include "buzzer_detect.h"
#include "referee.h"

uint32_t dwt_count_fdcan;
float dwt_period_fdcan;

RC_ctrl_t gimbal_rc;
void get_Newremote_measure(RC_ctrl_t *newremote_msg, uint8_t Rx_data[8]);
void Chassis_send_referee();
static uint32_t dwt_code_fdcan_count = 0;
fp32 dwt_code_fdcan = 0;

typedef struct
{
    int16_t MotorDriveCurrent[2];
    int16_t MotorDriveSpeed_RPS[2];
    int16_t MotorRubberCurrent[2];
    int16_t MotorRubberSpeed_RPS[2];
} power_temp_var_t;

power_temp_var_t power_var = {0};
void power_para_update(power_temp_var_t *para, dj_motor_state_t dj_motor[2], dm_motor_state_t dm_motor[2]);

extern QueueHandle_t print_queue;
extern QueueHandle_t log_queue;
extern uint8_t ins_ok_flag;
void fdcan_task(void const *argument)
{
    /****device enable****/
    ADD_PRINT("into fdcan_task~\n");
    power_init();

    bsp_fdcan_filterinit(FDCAN1_DEV);
    bsp_fdcan_filterinit(FDCAN2_DEV);
    bsp_fdcan_filterinit(FDCAN3_DEV);
    acv.cap_state.cap_send_msg.can_send_id = CHASSIS_TO_CAP;
    while (acv.init_state.device_online.rc_online == 0)
    {

        vTaskDelay(20);
    };
    vTaskDelay(1200);

    /****motor enable****/
    for (uint8_t i = 0; i < 3; ++i)
    {
        joint_motor_init(&dm_motor_state[DM_JOINT_MOTOR_INDEX + 0], &hfdcan2, SED_DM_8009P_1, MIT_MODE);
        vTaskDelay(2);
        joint_motor_init(&dm_motor_state[DM_JOINT_MOTOR_INDEX + 1], &hfdcan2, SED_DM_8009P_2, MIT_MODE);
        vTaskDelay(2);
        joint_motor_init(&dm_motor_state[DM_JOINT_MOTOR_INDEX + 2], &hfdcan2, SED_DM_8009P_3, MIT_MODE);
        vTaskDelay(2);
        joint_motor_init(&dm_motor_state[DM_JOINT_MOTOR_INDEX + 3], &hfdcan2, SED_DM_8009P_4, MIT_MODE);
        vTaskDelay(2);
    }

    for (uint8_t i = 0; i < 4; ++i)
    {
        helm_motor_init(&dm_motor_state[0], &hfdcan1, REC_DM_LEFT, MIT_MODE);
        vTaskDelay(2);
        helm_motor_init(&dm_motor_state[1], &hfdcan1, REC_DM_RIGHT, MIT_MODE);
        vTaskDelay(2);
    }
    vTaskDelay(10);
    /****motor init correct****/
    for (uint8_t i = 0; i < 2; ++i)
    {

        dm_motor_state[i].init_pos = 0;

        dm_mit_ctrl(dm_motor_state[i].hcan,
                    dm_motor_state[i].id,
                    dm_motor_state[i].init_pos,
                    0,
                    0.7f,
                    0.08f,
                    0);
    }
    vTaskDelay(400);

    uint32_t system_clock_fdcan = osKernelSysTick();
    while (ins_ok_flag == 0)
    {
        vTaskDelay(2);
    }
    acv.init_state.device_online.chassis_online = 1;

    static uint16_t cap_send_count = 0;
    static uint8_t dm_send_index = 0;
    ADD_LOG("fdcan_task finish init\n");
    while (1)
    {
        DWT_GetDeltaT(&dwt_code_fdcan_count);
        dwt_period_fdcan = DWT_GetDeltaT(&dwt_count_fdcan);
        dm_send_index++;
        dm_send_index = dm_send_index & 1;

        /*joint send */
        if (dm_motor_state[DM_JOINT_MOTOR_INDEX + dm_send_index * 2].dm_motor_ctrpara.send_count != 0)
            dm_motor_state[DM_JOINT_MOTOR_INDEX + dm_send_index * 2].loss_rate = (1 -
                                                                                  (float)dm_motor_state[DM_JOINT_MOTOR_INDEX + dm_send_index * 2].dm_motor_feedback.rec_count /
                                                                                      dm_motor_state[DM_JOINT_MOTOR_INDEX + dm_send_index * 2].dm_motor_ctrpara.send_count) *
                                                                                 100;
        if (dm_motor_state[DM_JOINT_MOTOR_INDEX + dm_send_index * 2 + 1].dm_motor_ctrpara.send_count != 0)
            dm_motor_state[DM_JOINT_MOTOR_INDEX + dm_send_index * 2 + 1].loss_rate = (1 -
                                                                                      (float)dm_motor_state[DM_JOINT_MOTOR_INDEX + dm_send_index * 2 + 1].dm_motor_feedback.rec_count /
                                                                                          dm_motor_state[DM_JOINT_MOTOR_INDEX + dm_send_index * 2 + 1].dm_motor_ctrpara.send_count) *
                                                                                     100;
        dm_mit_ctrl(dm_motor_state[DM_JOINT_MOTOR_INDEX + dm_send_index * 2].hcan,
                    dm_motor_state[DM_JOINT_MOTOR_INDEX + dm_send_index * 2].id,
                    dm_motor_state[DM_JOINT_MOTOR_INDEX + dm_send_index * 2].dm_motor_ctrpara.pos,
                    0, // 0, 0, 0);
                    dm_motor_state[DM_JOINT_MOTOR_INDEX + dm_send_index * 2].dm_motor_ctrpara.kp,
                    dm_motor_state[DM_JOINT_MOTOR_INDEX + dm_send_index * 2].dm_motor_ctrpara.kd,
                    dm_motor_state[DM_JOINT_MOTOR_INDEX + dm_send_index * 2].dm_motor_ctrpara.t_ff);

        vTaskDelay(1);
        // DWT_Delay(0.00027f);
        /****helm send****/
        if (dm_motor_state[dm_send_index].dm_motor_ctrpara.send_count != 0)
            dm_motor_state[dm_send_index].loss_rate = (1 -
                                                       (float)dm_motor_state[dm_send_index].dm_motor_feedback.rec_count /
                                                           dm_motor_state[dm_send_index].dm_motor_ctrpara.send_count) *
                                                      100;

        dm_mit_ctrl(dm_motor_state[dm_send_index].hcan,
                    dm_motor_state[dm_send_index].id,
                    dm_motor_state[dm_send_index].dm_motor_ctrpara.pos,
                    0,
                    dm_motor_state[dm_send_index].dm_motor_ctrpara.kp * acv.hardware_set.buffer_rate,
                    dm_motor_state[dm_send_index].dm_motor_ctrpara.kd,
                    dm_motor_state[dm_send_index].dm_motor_ctrpara.t_ff * acv.hardware_set.buffer_rate);

        /*cap send*/
        cap_send_count++;
        if (cap_send_count > 10)
        {
            Chassis_send_referee();
            CAN_cmd_cap(&acv.cap_state.cap_send_msg);
            cap_send_count = 0;
        }

        /*function flag*/

        if ((acv.test_flag.set_helm_zero == 1))
        {
            for (uint8_t i = 0; i < 2; ++i)
            {
                dm_save_motor_zero(dm_motor_state[i].hcan, dm_motor_state[i].id, dm_motor_state[i].mode);
            }
            acv.test_flag.set_helm_zero = 0;
        }
        else if ((dm_motor_state[0].dm_motor_feedback.state >= 8) || (dm_motor_state[1].dm_motor_feedback.state >= 8))
        {
            dm_enable_motor_mode(dm_motor_state[0].hcan, dm_motor_state[0].id, MIT_MODE);
            vTaskDelay(2);
            dm_enable_motor_mode(dm_motor_state[1].hcan, dm_motor_state[1].id, MIT_MODE);
            vTaskDelay(2);
        }

        if ((acv.test_flag.set_joint_zero == 1))
        {
            for (uint8_t i = 2; i < 6; ++i)
            {
                dm_save_motor_zero(dm_motor_state[i].hcan, dm_motor_state[i].id, dm_motor_state[i].mode);
            }
            acv.test_flag.set_joint_zero = 0;
        }
        for (uint8_t i = 2; i < 6; ++i)
        {
            if (dm_motor_state[i].dm_motor_feedback.state >= 8)
            {
                dm_enable_motor_mode(dm_motor_state[i].hcan, dm_motor_state[i].id, MIT_MODE);
                vTaskDelay(2);
            }
        }
        if (acv.rc_mode == WHEEL_NORMAL_MODE || acv.rc_mode == SPIN_NORMAL_MODE)
        {
            power_para_update(&power_var, &dj_motor_state[0], &dm_motor_state[0]);
            power_control(&power_var.MotorDriveCurrent[0],
                          &power_var.MotorDriveSpeed_RPS[0],
                          &power_var.MotorRubberCurrent[0],
                          &power_var.MotorRubberSpeed_RPS[0],
                          acv.hardware_set.power_limit);

            /*wheel send*/
            dj_motor_send_current(&hfdcan1, SED_WHEEL,
                                  0,
                                  (int16_t)((float)dj_motor_state[0].dji_motor_ctrpara.current_set * power_data.Ratio * acv.hardware_set.buffer_rate),
                                  (int16_t)((float)dj_motor_state[1].dji_motor_ctrpara.current_set * power_data.Ratio * acv.hardware_set.buffer_rate),
                                  0);
        }
        else
        {
            dj_motor_send_current(&hfdcan1, SED_WHEEL,
                                  0,
                                  (int16_t)((float)dj_motor_state[0].dji_motor_ctrpara.current_set * acv.hardware_set.buffer_rate),
                                  (int16_t)((float)dj_motor_state[1].dji_motor_ctrpara.current_set * acv.hardware_set.buffer_rate),
                                  0);
        }
        dm_mit_ctrl(dm_motor_state[DM_JOINT_MOTOR_INDEX + dm_send_index * 2 + 1].hcan,
                    dm_motor_state[DM_JOINT_MOTOR_INDEX + dm_send_index * 2 + 1].id,
                    dm_motor_state[DM_JOINT_MOTOR_INDEX + dm_send_index * 2 + 1].dm_motor_ctrpara.pos,
                    0, // 0, 0, 0);
                    dm_motor_state[DM_JOINT_MOTOR_INDEX + dm_send_index * 2 + 1].dm_motor_ctrpara.kp,
                    dm_motor_state[DM_JOINT_MOTOR_INDEX + dm_send_index * 2 + 1].dm_motor_ctrpara.kd,
                    dm_motor_state[DM_JOINT_MOTOR_INDEX + dm_send_index * 2 + 1].dm_motor_ctrpara.t_ff);

        dwt_code_fdcan = DWT_GetDeltaT(&dwt_code_fdcan_count);
        vTaskDelay(1);
        // vTaskDelayUntil(&system_clock_fdcan, 1);
    }
}

void helm_motor_init(dm_motor_state_t *motor, FDCAN_HandleTypeDef *hcan, uint8_t id, uint16_t mode)
{
    motor->id = id;
    motor->mode = mode;
    motor->hcan = hcan;
    dm_enable_motor_mode(motor->hcan, motor->id, motor->mode);
}

void joint_motor_init(dm_motor_state_t *motor, FDCAN_HandleTypeDef *hcan, uint8_t id, uint16_t mode)
{
    motor->id = id;
    motor->mode = mode;
    motor->hcan = hcan;
    dm_enable_motor_mode(motor->hcan, motor->id, motor->mode);
}
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != RESET)
    {
        FDCAN_RxHeaderTypeDef RxHeader;
        uint8_t RxData[8];
        if (hfdcan->Instance == FDCAN1)
        {
            HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData);
            switch (RxHeader.Identifier)
            {
            case (REC_DM_LEFT):
                dm4310_fbdata(&dm_motor_state[0].dm_motor_feedback, RxData, 8);
                BUZZER_DETECT(DM_LEFT_1);
                break;
            case (REC_DM_RIGHT):
                dm4310_fbdata(&dm_motor_state[1].dm_motor_feedback, RxData, 8);
                BUZZER_DETECT(DM_RIGHT_1);
                break;
            case (REC_WHEEL_LEFT):
                get_dji_motor_measure(&dj_motor_state[0].dji_motor_feedback, RxData);
                if (dj_motor_state[0].dji_motor_feedback.ecd - dj_motor_state[0].dji_motor_feedback.last_ecd > acv.chassis_config.wheel_config[0].encode_max / 2)
                    dj_motor_state[0].count--;
                else if (dj_motor_state[0].dji_motor_feedback.ecd - dj_motor_state[0].dji_motor_feedback.last_ecd < -acv.chassis_config.wheel_config[0].encode_max / 2)
                    dj_motor_state[0].count++;

                dj_motor_state[0].v = (float)dj_motor_state[0].dji_motor_feedback.speed_rpm / 60 * acv.chassis_config.wheel_config[0].wheel_perimeter / 14;
                BUZZER_DETECT(DJ_LEFT_1);
                break;
            case (REC_WHEEL_RIGHT):
                get_dji_motor_measure(&dj_motor_state[1].dji_motor_feedback, RxData);
                if (dj_motor_state[1].dji_motor_feedback.ecd - dj_motor_state[1].dji_motor_feedback.last_ecd > acv.chassis_config.wheel_config[1].encode_max / 2)
                    dj_motor_state[1].count--;
                else if (dj_motor_state[1].dji_motor_feedback.ecd - dj_motor_state[1].dji_motor_feedback.last_ecd < -acv.chassis_config.wheel_config[1].encode_max / 2)
                    dj_motor_state[1].count++;

                dj_motor_state[1].v = (float)dj_motor_state[1].dji_motor_feedback.speed_rpm / 60 * acv.chassis_config.wheel_config[1].wheel_perimeter / 14;
                BUZZER_DETECT(DJ_RIGHT_1);
                break;

            default:
                break;
            }
        }
        else if (hfdcan->Instance == FDCAN2)
        {
            HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData);
            switch (RxHeader.Identifier)
            {

            case (REC_DM_8009P_1):
                dm8009_fbdata(&dm_motor_state[2].dm_motor_feedback, RxData, 8);
                BUZZER_DETECT(JOINT1);
                break;
            case (REC_DM_8009P_2):
                dm8009_fbdata(&dm_motor_state[3].dm_motor_feedback, RxData, 8);
                BUZZER_DETECT(JOINT2);
                break;
            case (REC_DM_8009P_3):
                dm8009_fbdata(&dm_motor_state[4].dm_motor_feedback, RxData, 8);
                BUZZER_DETECT(JOINT3);
                break;
            case (REC_DM_8009P_4):
                dm8009_fbdata(&dm_motor_state[5].dm_motor_feedback, RxData, 8);
                BUZZER_DETECT(JOINT4);
                break;

            case (CAP_TO_CHASSIS):
                get_Newcap_measure(&acv.cap_state.cap_recv_msg, RxData);
                acv.cap_state.cap_recv_period = DWT_GetDeltaT(&acv.cap_state.cap_recv_count);
                BUZZER_DETECT(CAP_LOSE);
                break;
            case (REC_POWER_CALI):
                get_power_cali_device(RxData);
                break;
            default:
                break;
            }
        }
        else if (hfdcan->Instance == FDCAN3)
        {
            HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData);
            switch (RxHeader.Identifier)
            {
            case (0x200 | TOF_ID):
                uint8_t tof_id = (RxHeader.Identifier & 0x07) - 1;
                Tof_sense.Tofsnese_can[tof_id].ID = RxHeader.Identifier;
                Tof_can_Unpack_Data(tof_id, RxData);
                break;
            case GIMBAL_TO_CHASSIS_ID:
                get_Newremote_measure(&gimbal_rc, RxData);
                BUZZER_DETECT(RC_LOSE);
                if (gimbal_rc.rc.s[0] != 0)
                {
                    acv.init_state.device_online.rc_online = 1;
                }
                break;
            case FDCAN_6020_YAW_ID:
            {
                get_dji_motor_measure(&dj_motor_state[2].dji_motor_feedback, RxData);
                break;
            }
            default:
                break;
            }
        }
    }
}

void get_power_cali_device(uint8_t *rx_data)
{
    float voltage = 0.0f;
    float current = 0.0f;
    current = (float)(((int16_t)rx_data[1] << 8) | (int16_t)(rx_data[0])) / 100;
    voltage = (float)(((int16_t)rx_data[3] << 8) | (int16_t)(rx_data[2])) / 100;
    acv.sensor_state.power_cali = voltage * current;
}

void power_para_update(power_temp_var_t *para, dj_motor_state_t dj_motor[2], dm_motor_state_t dm_motor[2])
{
    para->MotorDriveCurrent[0] = (int16_t)(dj_motor[0].dji_motor_feedback.feedback_current);
    para->MotorDriveCurrent[1] = (int16_t)(dj_motor[1].dji_motor_feedback.feedback_current);
    para->MotorDriveSpeed_RPS[0] = (int16_t)((float)dj_motor[0].dji_motor_feedback.speed_rpm);
    para->MotorDriveSpeed_RPS[1] = (int16_t)((float)dj_motor[1].dji_motor_feedback.speed_rpm);
    para->MotorRubberCurrent[0] = (int16_t)(dm_motor[0].dm_motor_feedback.tor);
    para->MotorRubberCurrent[1] = (int16_t)(dm_motor[1].dm_motor_feedback.tor);
    para->MotorRubberSpeed_RPS[0] = (int16_t)(dm_motor[0].dm_motor_feedback.vel / 2 / 3.1415926f * 60);
    para->MotorRubberSpeed_RPS[1] = (int16_t)(dm_motor[1].dm_motor_feedback.vel / 2 / 3.1415926f * 60);
}
// µ◊≈ÃΩ‚À„‘∆Ã® ˝æ›
void get_Newremote_measure(RC_ctrl_t *newremote_msg, uint8_t Rx_data[8])
{
    newremote_msg->rc.ch[0] = (int16_t)((Rx_data[0] - 110) * 6);
    newremote_msg->rc.ch[1] = (int16_t)((Rx_data[1] - 110) * 6);
    newremote_msg->rc.ch[2] = (int16_t)((Rx_data[2] - 110) * 6);
    newremote_msg->rc.ch[3] = (int16_t)((Rx_data[3] - 110) * 6);
    newremote_msg->rc.ch[4] = (int16_t)((Rx_data[4] - 110) * 6);
    newremote_msg->rc.s[0] = Rx_data[5] & 0x03;
    newremote_msg->rc.s[1] = Rx_data[5] >> 4;
    newremote_msg->key.v = (uint16_t)(Rx_data[6] << 8) | Rx_data[7];
}

const RC_ctrl_t *get_gimbal_control_point()
{
    return &gimbal_rc;
}

void Chassis_send_referee()
{
    uint8_t referee_send[8] = {0};
    referee_send[0] = referee_data.power_heat.shooter_17mm_1_barrel_heat >> 8;
    referee_send[1] = referee_data.power_heat.shooter_17mm_1_barrel_heat;
    referee_send[2] = referee_data.robot_status.shooter_barrel_heat_limit >> 8;
    referee_send[3] = referee_data.robot_status.shooter_barrel_heat_limit;
    referee_send[4] = (uint16_t)referee_data.shoot.initial_speed * 1000 >> 8;
    referee_send[5] = (uint16_t)referee_data.shoot.initial_speed * 1000;
    referee_send[6] = 0;
    referee_send[7] = 0;

    bsp_fdcan_send(FDCAN3_DEV, CHASSIS_TO_GIMBAL_ID, referee_send, 8);
}
