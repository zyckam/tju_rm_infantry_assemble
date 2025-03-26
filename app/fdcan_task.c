/*
主要是fdcan线上的电机和传感器，以及额外的rs485电机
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
    rs485_uart_init();
    helm_motor_init(&dm_motor_state[0], &hfdcan1, REC_DM_LEFT, MIT_MODE);
    helm_motor_init(&dm_motor_state[1], &hfdcan1, REC_DM_RIGHT, MIT_MODE);

    vTaskDelay(10);
    uint32_t system_clock = osKernelSysTick();
    while (1)
    {
        taskENTER_CRITICAL();
        for (uint8_t i = 0; i < 2; ++i)
        {
            dm_mit_ctrl(dm_motor_state[i].hcan,
                        dm_motor_state[i].id,
                        acv.helm_omni_state.helm_angle_set[i],
                        0,
                        acv.chassis_config.pid_config.helm_pid_config[i].Kp,
                        acv.chassis_config.pid_config.helm_pid_config[i].Kd,
                        0);
        }

        unitree_motor_send_data(&GO_8010_send[LEFT_OUT_MOTOR]);
        unitree_motor_send_data(&GO_8010_send[RIGHT_OUT_MOTOR]);
        taskEXIT_CRITICAL();
        DWT_Delay(0.00035f);
        taskENTER_CRITICAL();
        unitree_motor_send_data(&GO_8010_send[LEFT_IN_MOTOR]);
        unitree_motor_send_data(&GO_8010_send[RIGHT_IN_MOTOR]);
        dj_motor_send_current(&hfdcan1, SED_WHEEL, 0, 0,
                              dj_motor_state[0].dji_motor_ctrpara.current_set,
                              dj_motor_state[1].dji_motor_ctrpara.current_set);
        taskEXIT_CRITICAL();
        vTaskDelayUntil(&system_clock, 1);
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

                break;
            case (REC_DM_RIGHT):

                break;
            case (REC_WHEEL_LEFT):

                break;
            case (REC_WHEEL_RIGHT):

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