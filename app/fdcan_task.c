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
void fdcan_task(void const *argument)
{
    bsp_fdcan_filterinit(FDCAN1_DEV);
    bsp_fdcan_filterinit(FDCAN2_DEV);
    bsp_fdcan_filterinit(FDCAN3_DEV);
    HAL_UART_Receive_DMA(&huart2, (uint8_t *)RxBuffer[0], sizeof(RxBuffer[0]));
    HAL_UART_Receive_DMA(&huart3, (uint8_t *)RxBuffer[1], sizeof(RxBuffer[1]));
    rs485_uart_init();
    helm_motor_init(&dm_motor_state[0], &hfdcan1, REC_DM_LEFT, MIT_MODE);
    helm_motor_init(&dm_motor_state[1], &hfdcan1, REC_DM_RIGHT, MIT_MODE);
    while (acv.init_state.device_online.rc_online == 0)
    {
        vTaskDelay(1);
    };
    vTaskDelay(10);
    uint32_t system_clock = osKernelSysTick();
    while (1)
    {
        taskENTER_CRITICAL();
        for (uint8_t i = 0; i < 2; ++i)
        {
            dm_mit_ctrl(dm_motor_state[i].hcan,
                        dm_motor_state[i].id,
                        dm_motor_state[i].dm_motor_ctrpara.pos,
                        0,
                        acv.chassis_config.pid_config.helm_pid_config[i].Kp * dm_motor_state->motor_para_enable,
                        acv.chassis_config.pid_config.helm_pid_config[i].Kd * dm_motor_state->motor_para_enable,
                        0);
        }
        // RS485_TxMode1();
        // RS485_TxMode2();
        unitree_motor_send_data(&GO_8010_send[LEFT_OUT_MOTOR]);
        unitree_motor_send_data(&GO_8010_send[RIGHT_OUT_MOTOR]);
        // RS485_RxMode1();
        // RS485_RxMode2();
        taskEXIT_CRITICAL();
        DWT_Delay(0.00055f);
        taskENTER_CRITICAL();
        // RS485_TxMode1();
        // RS485_TxMode2();
        unitree_motor_send_data(&GO_8010_send[LEFT_IN_MOTOR]);
        unitree_motor_send_data(&GO_8010_send[RIGHT_IN_MOTOR]);
        // RS485_RxMode1();
        // RS485_RxMode2();
        dj_motor_send_current(&hfdcan1, SED_WHEEL, 0, 0,
                              dj_motor_state[0].dji_motor_ctrpara.current_set,
                              dj_motor_state[1].dji_motor_ctrpara.current_set);
        taskEXIT_CRITICAL();
        vTaskDelayUntil(&system_clock, 2);
    }
}

void helm_motor_init(dm_motor_state_t *motor, FDCAN_HandleTypeDef *hcan, uint8_t id, uint16_t mode)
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

                dj_motor_state[0].x = (dj_motor_state[0].count + dj_motor_state[0].dji_motor_feedback.ecd / acv.chassis_config.wheel_config[0].encode_max) * acv.chassis_config.wheel_config[0].wheel_perimeter;
                break;
            case (REC_WHEEL_RIGHT):
                get_dji_motor_measure(&dj_motor_state[1].dji_motor_feedback, RxData);
                if (dj_motor_state[1].dji_motor_feedback.ecd - dj_motor_state[1].dji_motor_feedback.last_ecd > acv.chassis_config.wheel_config[1].encode_max / 2)
                    dj_motor_state[1].count--;
                else if (dj_motor_state[1].dji_motor_feedback.ecd - dj_motor_state[1].dji_motor_feedback.last_ecd < -acv.chassis_config.wheel_config[1].encode_max / 2)
                    dj_motor_state[1].count++;

                dj_motor_state[1].x = (dj_motor_state[1].count + dj_motor_state[1].dji_motor_feedback.ecd / acv.chassis_config.wheel_config[1].encode_max) * acv.chassis_config.wheel_config[1].wheel_perimeter;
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