/*
主�?�是fdcan线上的电机和传感�?，以及�?��?�的rs485电机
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
uint32_t dwt_count_fdcan;
float dwt_period_fdcan;
void fdcan_task(void const *argument)
{

    bsp_fdcan_filterinit(FDCAN1_DEV);
    bsp_fdcan_filterinit(FDCAN2_DEV);
    bsp_fdcan_filterinit(FDCAN3_DEV);
    while (acv.init_state.device_online.rc_online == 0)
    {
        helm_motor_init(&dm_motor_state[0], &hfdcan1, REC_DM_LEFT, MIT_MODE);
        helm_motor_init(&dm_motor_state[1], &hfdcan1, REC_DM_RIGHT, MIT_MODE);
        vTaskDelay(200);
    };
    rs485_uart_init();
    HAL_UART_Receive_IT(&huart3, (uint8_t *)RxBuffer[1], sizeof(RxBuffer[1]));
    HAL_UART_Receive_DMA(&huart2, (uint8_t *)RxBuffer[0], sizeof(RxBuffer[0]));
    vTaskDelay(100);

    // GO_8010_send[1].W = 1.4f;
    // GO_8010_send[1].K_W = 0.12f;
    // GO_8010_send[3].W = 1.4f;
    // GO_8010_send[3].K_W = 0.12f;
    // /*init 200ms*/
    // vTaskDelay(300);
    // while (
    //     // (acv.init_state.state_init.leg_init[0] == 0) ||
    //     (acv.init_state.state_init.leg_init[1] == 0) ||
    //     // (acv.init_state.state_init.leg_init[2] == 0) ||
    //     (acv.init_state.state_init.leg_init[3] == 0))
    // {
    //     for (uint8_t j = 0; j < 4; ++j)
    //     {
    //         unitree_motor_send_data(&GO_8010_send[j]);
    //         vTaskDelay(1);
    //         if (fabs(GO_8010_recv[j].W - GO_8010_send[j].W) > 1.1f)
    //         {

    //             acv.init_state.state_init.leg_init_count[j]++;
    //             if (acv.init_state.state_init.leg_init_count[j] > 50)
    //             {
    //                 acv.init_state.state_init.leg_init[j] = 1;
    //             }
    //         }
    //     }
    // }

    /*200ms*/
    for (uint16_t i = 0; i < 50; ++i)
    {
        for (uint8_t j = 0; j < 4; ++j)
        {
            unitree_motor_send_data(&GO_8010_send[j]);
            GO_8010_recv[j].init_pos_offset += GO_8010_recv[j].Pos;
            vTaskDelay(1);
        }
    }
    for (uint8_t i = 0; i < 4; ++i)
    {
        GO_8010_recv[i].init_pos_offset /= 50;
        GO_8010_send[i].W = 0.0f;
        GO_8010_send[i].K_W = 0.02f;
        unitree_motor_send_data(&GO_8010_send[i]);
        vTaskDelay(1);
    }
    // acv.init_state.state_init.init_pos = 1;

    // GO_8010_send[1].W = 0.0f;
    // GO_8010_send[1].K_W = 0.02f;
    // GO_8010_send[3].W = 0.0f;
    // GO_8010_send[3].K_W = 0.02f;

    vTaskDelay(200);

    helm_motor_init(&dm_motor_state[0], &hfdcan1, REC_DM_LEFT, MIT_MODE);
    helm_motor_init(&dm_motor_state[1], &hfdcan1, REC_DM_RIGHT, MIT_MODE);
    vTaskDelay(1);
    uint32_t system_clock_fdcan = osKernelSysTick();
    acv.init_state.device_online.chassis_online = 1;

    static uint16_t rs485_send_index = 0;
    while (1)
    {

        dwt_period_fdcan = DWT_GetDeltaT(&dwt_count_fdcan);
        for (uint8_t i = 0; i < 2; ++i)
        {
            dm_mit_ctrl(dm_motor_state[i].hcan,
                        dm_motor_state[i].id,
                        0,
                        0,
                        0,
                        0,
                        dm_motor_state[i].dm_motor_ctrpara.t_ff);
        }
        /*usart3 must before usart2*/

        // DWT_Delay(0.0001f);
        // // unitree_motor_send_data(&GO_8010_send[LEFT_IN_MOTOR]);
        // // unitree_motor_send_data(&GO_8010_send[RIGHT_IN_MOTOR]);
        // DWT_Delay(0.0004f);

        // DWT_Delay(0.0001f);

        unitree_motor_send_data(&GO_8010_send[rs485_send_index]);

        // vTaskDelay(1);

        rs485_send_index++;
        if (rs485_send_index > 3)
            rs485_send_index = 0;

        dj_motor_send_current(&hfdcan1, SED_WHEEL,
                              0,
                              dj_motor_state[0].dji_motor_ctrpara.current_set,
                              dj_motor_state[1].dji_motor_ctrpara.current_set,
                              0);

        vTaskDelayUntil(&system_clock_fdcan, 1);
    }
}

void helm_motor_init(dm_motor_state_t *motor, FDCAN_HandleTypeDef *hcan, uint8_t id, uint16_t mode)
{
    motor->id = id;
    motor->mode = mode;
    motor->hcan = hcan;
    // if (id == REC_DM_LEFT)
    // {
    //     motor->dm_motor_ctrpara.kp = acv.chassis_config.pid_config.helm_pid_config[0].Kp;
    //     motor->dm_motor_ctrpara.kd = acv.chassis_config.pid_config.helm_pid_config[0].Kd;
    // }
    // else if (id == REC_DM_RIGHT)
    // {
    //     motor->dm_motor_ctrpara.kp = acv.chassis_config.pid_config.helm_pid_config[1].Kp;
    //     motor->dm_motor_ctrpara.kd = acv.chassis_config.pid_config.helm_pid_config[1].Kd;
    // }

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
                acv.helm_omni_state.helm_angle[0] = dm_motor_state[0].dm_motor_feedback.pos - acv.chassis_config.helm_config[0].angle_offset;
                break;
            case (REC_DM_RIGHT):
                dm4310_fbdata(&dm_motor_state[1].dm_motor_feedback, RxData, 8);
                acv.helm_omni_state.helm_angle[1] = dm_motor_state[1].dm_motor_feedback.pos - acv.chassis_config.helm_config[1].angle_offset;
                break;
            case (REC_WHEEL_LEFT):
                get_dji_motor_measure(&dj_motor_state[0].dji_motor_feedback, RxData);
                if (dj_motor_state[0].dji_motor_feedback.ecd - dj_motor_state[0].dji_motor_feedback.last_ecd > acv.chassis_config.wheel_config[0].encode_max / 2)
                    dj_motor_state[0].count--;
                else if (dj_motor_state[0].dji_motor_feedback.ecd - dj_motor_state[0].dji_motor_feedback.last_ecd < -acv.chassis_config.wheel_config[0].encode_max / 2)
                    dj_motor_state[0].count++;

                dj_motor_state[0].v = (float)dj_motor_state[0].dji_motor_feedback.speed_rpm / 60 * acv.chassis_config.wheel_config[0].wheel_perimeter / 19;
                break;
            case (REC_WHEEL_RIGHT):
                get_dji_motor_measure(&dj_motor_state[1].dji_motor_feedback, RxData);
                if (dj_motor_state[1].dji_motor_feedback.ecd - dj_motor_state[1].dji_motor_feedback.last_ecd > acv.chassis_config.wheel_config[1].encode_max / 2)
                    dj_motor_state[1].count--;
                else if (dj_motor_state[1].dji_motor_feedback.ecd - dj_motor_state[1].dji_motor_feedback.last_ecd < -acv.chassis_config.wheel_config[1].encode_max / 2)
                    dj_motor_state[1].count++;

                dj_motor_state[1].v = (float)dj_motor_state[1].dji_motor_feedback.speed_rpm / 60 * acv.chassis_config.wheel_config[1].wheel_perimeter / 19;
                break;

            default:
                break;
            }
        }
        else if (hfdcan->Instance == FDCAN2)
        {
            HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData);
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

            default:
                break;
            }
        }
    }
}