/*support go1_motor*/
#include "unitree_motor.h"
#include "arm_math.h"
#include "usart.h"
#include "dma.h"
#include "user_lib.h"
#include "crc_ccitt.h"
#include "main_task.h"
#include "bsp_dwt.h"
#include "buzzer_detect.h"
// two rs485 four motor
/*
1. 若id冲突，则rs485在逻辑分析仪上出现断断续续的数据，表现为随机进空闲中断
*/
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;
extern DMA_HandleTypeDef hdma_usart2_rx;
extern DMA_HandleTypeDef hdma_usart3_rx;

float go_8010_period[4];
uint32_t go_8010_count[4];

__attribute__((section(".dma_buffer"), aligned(4)))
MotorCmd_t GO_8010_send[4];
__attribute__((section(".dma_buffer"), aligned(4)))
uint8_t RxBuffer[2][32] = {0};

MotorData_t GO_8010_recv[4] = {0};

void rs485_uart_init(void)
{

    for (uint8_t i = 0; i < 4; ++i)
    {
        GO_8010_send[i].mode = 1;
        if (i < 2)
            GO_8010_send[i].rs485_bus = &huart2;
        else
            GO_8010_send[i].rs485_bus = &huart3;
        /**************/
        if (i == 3)
        {
            GO_8010_send[i].rs485_bus = &huart2;
        }
        GO_8010_send[i].motor_rx = &GO_8010_recv[i];
    }
    GO_8010_send[0].id = 3;
    GO_8010_send[1].id = 4;
    GO_8010_send[2].id = 0;
    GO_8010_send[3].id = 0;
    __HAL_UART_CLEAR_IDLEFLAG(&huart2);
    __HAL_UART_ENABLE_IT(&huart2, UART_IT_IDLE);

    __HAL_UART_CLEAR_IDLEFLAG(&huart3);
    __HAL_UART_ENABLE_IT(&huart3, UART_IT_IDLE);

    // RS485_RxMode1();
    // RS485_RxMode2();
    // RS485_RxMode();
    DWT_Delay(0.001f);
}

void USART2_IRQHandler(void)
{
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_IDLE))
    {
        HAL_UART_Receive_DMA(&huart2, (uint8_t *)RxBuffer[0], sizeof(RxBuffer[0]));
        if ((RxBuffer[0][0] == 0xfd && RxBuffer[0][1] == 0xee) || (RxBuffer[0][16] == 0xfd && RxBuffer[0][17] == 0xee))
        {
            if ((RxBuffer[0][2] & 0x0f) == GO_8010_send[LEFT_OUT_MOTOR].id)
            {
                memcpy(&GO_8010_recv[LEFT_OUT_MOTOR].motor_recv_data, &RxBuffer[0], sizeof(GO_8010_recv[LEFT_OUT_MOTOR].motor_recv_data));
                memset(&RxBuffer[0][0], 0, sizeof(RxBuffer[0]) / 2);
                extract_data(&GO_8010_recv[LEFT_OUT_MOTOR]);
                go_8010_period[LEFT_OUT_MOTOR] = DWT_GetDeltaT(&go_8010_count[LEFT_OUT_MOTOR]);
                BUZZER_DETECT(GO_LEFT_1);
            }

            else if ((RxBuffer[0][18] & 0x0f) == GO_8010_send[LEFT_OUT_MOTOR].id)
            {
                memcpy(&GO_8010_recv[LEFT_OUT_MOTOR].motor_recv_data, &RxBuffer[0][16], sizeof(GO_8010_recv[LEFT_OUT_MOTOR].motor_recv_data));
                memset(&RxBuffer[0][16], 0, sizeof(RxBuffer[0]) / 2);
                extract_data(&GO_8010_recv[LEFT_OUT_MOTOR]);
                go_8010_period[LEFT_OUT_MOTOR] = DWT_GetDeltaT(&go_8010_count[LEFT_OUT_MOTOR]);
                BUZZER_DETECT(GO_LEFT_1);
            }
            else if ((RxBuffer[0][2] & 0x0f) == GO_8010_send[LEFT_IN_MOTOR].id)
            {
                memcpy(&GO_8010_recv[LEFT_IN_MOTOR].motor_recv_data, &RxBuffer[0], sizeof(GO_8010_recv[LEFT_IN_MOTOR].motor_recv_data));
                memset(&RxBuffer[0][0], 0, sizeof(RxBuffer[0]) / 2);
                extract_data(&GO_8010_recv[LEFT_IN_MOTOR]);
                go_8010_period[LEFT_IN_MOTOR] = DWT_GetDeltaT(&go_8010_count[LEFT_IN_MOTOR]);
                BUZZER_DETECT(GO_LEFT_2);
            }
            else if ((RxBuffer[0][18] & 0x0f) == GO_8010_send[LEFT_IN_MOTOR].id)
            {
                memcpy(&GO_8010_recv[LEFT_IN_MOTOR].motor_recv_data, &RxBuffer[0][16], sizeof(GO_8010_recv[LEFT_IN_MOTOR].motor_recv_data));
                memset(&RxBuffer[0][16], 0, sizeof(RxBuffer[0]) / 2);
                extract_data(&GO_8010_recv[LEFT_IN_MOTOR]);
                go_8010_period[LEFT_IN_MOTOR] = DWT_GetDeltaT(&go_8010_count[LEFT_IN_MOTOR]);
                BUZZER_DETECT(GO_LEFT_2);
            }
            else if ((RxBuffer[0][2] & 0x0f) == GO_8010_send[RIGHT_IN_MOTOR].id)
            {
                memcpy(&GO_8010_recv[RIGHT_IN_MOTOR].motor_recv_data, &RxBuffer[0], sizeof(GO_8010_recv[RIGHT_IN_MOTOR].motor_recv_data));
                memset(&RxBuffer[0][0], 0, sizeof(RxBuffer[0]) / 2);
                extract_data(&GO_8010_recv[RIGHT_IN_MOTOR]);
                go_8010_period[RIGHT_IN_MOTOR] = DWT_GetDeltaT(&go_8010_count[RIGHT_IN_MOTOR]);
                BUZZER_DETECT(GO_RIGHT_2);
            }
            else if ((RxBuffer[0][18] & 0x0f) == GO_8010_send[RIGHT_IN_MOTOR].id)
            {
                memcpy(&GO_8010_recv[RIGHT_IN_MOTOR].motor_recv_data, &RxBuffer[0][16], sizeof(GO_8010_recv[RIGHT_IN_MOTOR].motor_recv_data));
                memset(&RxBuffer[0][16], 0, sizeof(RxBuffer[0]) / 2);
                extract_data(&GO_8010_recv[RIGHT_IN_MOTOR]);
                go_8010_period[RIGHT_IN_MOTOR] = DWT_GetDeltaT(&go_8010_count[RIGHT_IN_MOTOR]);
                BUZZER_DETECT(GO_RIGHT_2);
            }
        }
        else
        {
            memset(&RxBuffer[0][0], 0, sizeof(RxBuffer[0]));
            ((DMA_Stream_TypeDef *)hdma_usart2_rx.Instance)->NDTR = sizeof(RxBuffer[0]);
        }
        __HAL_UART_CLEAR_IDLEFLAG(&huart2);
    }
    HAL_UART_IRQHandler(&huart2);
}

void USART3_IRQHandler(void)
{

    /* 解决错误接受数据后无法发送的问题 */
    // if (USART3->ISR & USART_ISR_ORE)
    // {
    //     __HAL_UART_CLEAR_OREFLAG(&huart3); // 清除溢出错误标志
    //     HAL_UART_Receive_DMA(&huart3, (uint8_t *)RxBuffer[1], sizeof(RxBuffer[1]));
    // }
    // else if (USART3->ISR & USART_ISR_NE)
    // {
    //     __HAL_UART_CLEAR_NEFLAG(&huart3); // 清除噪声错误标志
    //     HAL_UART_Receive_DMA(&huart3, (uint8_t *)RxBuffer[1], sizeof(RxBuffer[1]));
    // }
    // else if (USART3->ISR & USART_ISR_FE)
    // {
    //     __HAL_UART_CLEAR_FEFLAG(&huart3); // 清除帧错误标志
    //     HAL_UART_Receive_DMA(&huart3, (uint8_t *)RxBuffer[1], sizeof(RxBuffer[1]));
    // }
    // else if (USART3->ISR & USART_ISR_PE)
    // {
    //     __HAL_UART_CLEAR_PEFLAG(&huart3); // 清除奇偶校验错误标志
    //     HAL_UART_Receive_DMA(&huart3, (uint8_t *)RxBuffer[1], sizeof(RxBuffer[1]));
    // }

    if (__HAL_UART_GET_FLAG(&huart3, UART_FLAG_IDLE))
    {
        __HAL_UART_CLEAR_IDLEFLAG(&huart3);
        HAL_UART_Receive_DMA(&huart3, (uint8_t *)RxBuffer[1], sizeof(RxBuffer[1]));
        if ((RxBuffer[1][0] == 0xfd && RxBuffer[1][1] == 0xee) || (RxBuffer[1][16] == 0xfd && RxBuffer[1][17] == 0xee))
        {
            if ((RxBuffer[1][2] & 0x0f) == GO_8010_send[RIGHT_OUT_MOTOR].id)
            {
                memcpy(&GO_8010_recv[RIGHT_OUT_MOTOR].motor_recv_data, &RxBuffer[1], sizeof(GO_8010_recv[RIGHT_OUT_MOTOR].motor_recv_data));
                memset(&RxBuffer[1][0], 0, sizeof(RxBuffer[1]) / 2);
                extract_data(&GO_8010_recv[RIGHT_OUT_MOTOR]);
                go_8010_period[RIGHT_OUT_MOTOR] = DWT_GetDeltaT(&go_8010_count[RIGHT_OUT_MOTOR]);
                BUZZER_DETECT(GO_RIGHT_1);
            }
            else if ((RxBuffer[1][18] & 0x0f) == GO_8010_send[RIGHT_OUT_MOTOR].id)
            {
                memcpy(&GO_8010_recv[RIGHT_OUT_MOTOR].motor_recv_data, &RxBuffer[1][16], sizeof(GO_8010_recv[RIGHT_OUT_MOTOR].motor_recv_data));
                memset(&RxBuffer[1][16], 0, sizeof(RxBuffer[1]) / 2);
                extract_data(&GO_8010_recv[RIGHT_OUT_MOTOR]);
                go_8010_period[RIGHT_OUT_MOTOR] = DWT_GetDeltaT(&go_8010_count[RIGHT_OUT_MOTOR]);
                BUZZER_DETECT(GO_RIGHT_1);
            }
            // if ((RxBuffer[1][2] & 0x0f) == GO_8010_send[RIGHT_IN_MOTOR].id)
            // {
            //     memcpy(&GO_8010_recv[RIGHT_IN_MOTOR].motor_recv_data, &RxBuffer[1], sizeof(GO_8010_recv[RIGHT_IN_MOTOR].motor_recv_data));
            //     memset(&RxBuffer[1][0], 0, sizeof(RxBuffer[1]) / 2);
            //     extract_data(&GO_8010_recv[RIGHT_IN_MOTOR]);
            //     go_8010_period[RIGHT_IN_MOTOR] = DWT_GetDeltaT(&go_8010_count[RIGHT_IN_MOTOR]);
            //     BUZZER_DETECT(GO_RIGHT_2);
            // }
            // else if ((RxBuffer[1][18] & 0x0f) == GO_8010_send[RIGHT_IN_MOTOR].id)
            // {
            //     memcpy(&GO_8010_recv[RIGHT_IN_MOTOR].motor_recv_data, &RxBuffer[1][16], sizeof(GO_8010_recv[RIGHT_IN_MOTOR].motor_recv_data));
            //     memset(&RxBuffer[1][16], 0, sizeof(RxBuffer[1]) / 2);
            //     extract_data(&GO_8010_recv[RIGHT_IN_MOTOR]);
            //     go_8010_period[RIGHT_IN_MOTOR] = DWT_GetDeltaT(&go_8010_count[RIGHT_IN_MOTOR]);
            //     BUZZER_DETECT(GO_RIGHT_2);
            // }
        }
        else
        {
            memset(&RxBuffer[1][0], 0, sizeof(RxBuffer[1]));
            ((DMA_Stream_TypeDef *)hdma_usart3_rx.Instance)->NDTR = sizeof(RxBuffer[1]);
        }
    }

    HAL_UART_IRQHandler(&huart3);
}

uint16_t debug_m = 0;
void unitree_motor_send_data(MotorCmd_t *motor_s)
{
    if (motor_s == NULL)
    {
        return;
    }

    VAL_LIMIT(motor_s->id, 0, 15);
    VAL_LIMIT(motor_s->mode, 0, 7);
    VAL_LIMIT(motor_s->K_P, 0.0f, 25.599f);
    VAL_LIMIT(motor_s->K_W, 0.0f, 25.599f);
    VAL_LIMIT(motor_s->T, -127.0f, 127.0f);
    VAL_LIMIT(motor_s->W, -800.0f, 800.0f);
    VAL_LIMIT(motor_s->Pos, -6.283f, 6.283f);
    motor_s->motor_send_data.head[0] = 0xFE;
    motor_s->motor_send_data.head[1] = 0xEE;
    motor_s->motor_send_data.mode.id = motor_s->id;
    motor_s->motor_send_data.mode.status = motor_s->mode & 0x01;
    motor_s->motor_send_data.mode.reserve = 0;
    motor_s->motor_send_data.comd.k_pos = motor_s->K_P / 25.6f * 32768.0f;
    motor_s->motor_send_data.comd.k_spd = motor_s->K_W / 25.6f * 32768.0f;

    if (motor_s == &GO_8010_send[0])
    {
        motor_s->motor_send_data.comd.pos_des = (-motor_s->Pos - motor_s->motor_rx->init_pos_offset) / 6.28318f * 32768.0f * REDUCTION_RATIO;
        motor_s->motor_send_data.comd.spd_des = -motor_s->W / 6.28318f * 256.0f * REDUCTION_RATIO;
        motor_s->motor_send_data.comd.tor_des = -motor_s->T * 256.0f;
    }
    else
    {
        motor_s->motor_send_data.comd.pos_des = (motor_s->Pos + motor_s->motor_rx->init_pos_offset) / 6.28318f * 32768.0f * REDUCTION_RATIO;
        motor_s->motor_send_data.comd.spd_des = motor_s->W / 6.28318f * 256.0f * REDUCTION_RATIO;
        motor_s->motor_send_data.comd.tor_des = motor_s->T * 256.0f;
    }

    motor_s->motor_send_data.CRC16 = crc_ccitt(0, (uint8_t *)&motor_s->motor_send_data, sizeof(RIS_ControlData_t) - sizeof(motor_s->motor_send_data.CRC16));
    debug_m = sizeof(motor_s->motor_send_data);
    HAL_UART_Transmit_DMA(motor_s->rs485_bus, (uint8_t *)&motor_s->motor_send_data, sizeof(motor_s->motor_send_data));
    motor_s->motor_rx->timeout++;
}

void extract_data(MotorData_t *motor_r)
{
    if (motor_r->motor_recv_data.head[0] != 0xFD || motor_r->motor_recv_data.head[1] != 0xEE)
    {
        motor_r->correct = 0;
        return;
    }
    motor_r->timeout--;
    motor_r->calc_crc = crc_ccitt(0, (uint8_t *)&motor_r->motor_recv_data, sizeof(RIS_MotorData_t) - sizeof(motor_r->motor_recv_data.CRC16));
    if (motor_r->motor_recv_data.CRC16 != motor_r->calc_crc)
    {
        memset(&motor_r->motor_recv_data, 0, sizeof(RIS_MotorData_t));
        motor_r->correct = 0;
        motor_r->bad_msg++;
        return;
    }
    else
    {
        motor_r->period_time = DWT_GetDeltaT(&motor_r->period_count);
        motor_r->motor_id = motor_r->motor_recv_data.mode.id;
        motor_r->mode = motor_r->motor_recv_data.mode.status;
        motor_r->Temp = motor_r->motor_recv_data.fbk.temp;
        motor_r->MError = motor_r->motor_recv_data.fbk.MError;

        if (motor_r == &GO_8010_recv[0])
        {
            motor_r->W = -((float)motor_r->motor_recv_data.fbk.speed / 256.0f) * 6.28318f / REDUCTION_RATIO;
            motor_r->T = -((float)motor_r->motor_recv_data.fbk.torque) / 256.0f;
            motor_r->Pos = -6.28318f * ((float)motor_r->motor_recv_data.fbk.pos) / 32768.0f / REDUCTION_RATIO;
        }
        else
        {
            motor_r->W = ((float)motor_r->motor_recv_data.fbk.speed / 256.0f) * 6.28318f / REDUCTION_RATIO;
            motor_r->T = ((float)motor_r->motor_recv_data.fbk.torque) / 256.0f;
            motor_r->Pos = 6.28318f * ((float)motor_r->motor_recv_data.fbk.pos) / 32768.0f / REDUCTION_RATIO;
        }

        if (acv.init_state.state_init.init_pos == 1)
        {
            motor_r->Pos -= motor_r->init_pos_offset;
        }
        motor_r->footForce = motor_r->motor_recv_data.fbk.force;
        motor_r->correct = 1;
        return;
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