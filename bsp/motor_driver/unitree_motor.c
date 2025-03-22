#include "unitree_motor.h"
#include "arm_math.h"
#include "usart.h"
#include "dma.h"
// two rs485 four motor
uint8_t RxBuffer[2][78];
uint8_t MOTOR_SEND_BUF[4][34];

uint32_t CRC_32 = 0;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;

MOTOR_send go_8010_send[4] =
    {
        {.id = 0,
         .rs485_bus = &huart2},
        {.id = 1,
         .rs485_bus = &huart2},
        {.id = 1,
         .rs485_bus = &huart3},
        {.id = 0,
         .rs485_bus = &huart3},
};

MOTOR_recv go_8010_recv[4] = {0};

uint32_t crc32_core(uint32_t *ptr, uint32_t len)
{
    uint32_t xbit = 0;
    uint32_t data = 0;
    uint32_t CRC32 = 0xFFFFFFFF;
    const uint32_t dwPolynomial = 0x04c11db7;
    for (uint32_t i = 0; i < len; i++)
    {
        xbit = ((unsigned int)1 << 31);
        data = ptr[i];
        for (uint32_t bits = 0; bits < 32; bits++)
        {
            if (CRC32 & 0x80000000)
            {
                CRC32 <<= 1;
                CRC32 ^= dwPolynomial;
            }
            else
                CRC32 <<= 1;
            if (data & xbit)
                CRC32 ^= dwPolynomial;

            xbit >>= 1;
        }
    }
    return CRC32;
}

void rs485_uart_init(void)
{
    __HAL_UART_CLEAR_IDLEFLAG(&huart2);
    __HAL_UART_ENABLE_IT(&huart2, UART_IT_IDLE);

    __HAL_UART_CLEAR_IDLEFLAG(&huart3);
    __HAL_UART_ENABLE_IT(&huart3, UART_IT_IDLE);
}

void USART2_IRQHandler(void)
{
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_IDLE))
    {
        HAL_UART_Receive_DMA(&huart2, (uint8_t *)RxBuffer[0], 78);
        if (RxBuffer[0][2] == go_8010_send[LEFT_OUT_MOTOR].id)
        {
            for (int i = 77; i >= 74; --i)
            {
                CRC_32 <<= 8;
                CRC_32 += RxBuffer[0][i];
            }
            if (CRC_32 == crc32_core((uint32_t *)RxBuffer[0], 18))
            {
                // detect_hook(CHASSIS_A1_4_TOE);
                unitree_data_recrive(&go_8010_recv[LEFT_OUT_MOTOR], RxBuffer[0]);
            }
        }
        else if (RxBuffer[0][2] == go_8010_send[LEFT_IN_MOTOR].id)
        {
            for (int i = 77; i >= 74; --i)
            {
                CRC_32 <<= 8;
                CRC_32 += RxBuffer[0][i];
            }
            if (CRC_32 == crc32_core((uint32_t *)RxBuffer[0], 18))
            {
                // detect_hook(CHASSIS_A1_4_TOE);
                unitree_data_recrive(&go_8010_recv[LEFT_IN_MOTOR], RxBuffer[0]);
            }
        }
        __HAL_UART_CLEAR_IDLEFLAG(&huart2);
    }
    HAL_UART_IRQHandler(&huart2);
}

void USART3_IRQHandler(void)
{
    if (__HAL_UART_GET_FLAG(&huart3, UART_FLAG_IDLE))
    {
        HAL_UART_Receive_DMA(&huart3, (uint8_t *)RxBuffer[1], 78);
        if (RxBuffer[1][2] == go_8010_send[RIGHT_IN_MOTOR].id)
        {
            for (int i = 77; i >= 74; --i)
            {
                CRC_32 <<= 8;
                CRC_32 += RxBuffer[1][i];
            }
            if (CRC_32 == crc32_core((uint32_t *)RxBuffer[1], 18))
            {
                // detect_hook(CHASSIS_A1_4_TOE);
                unitree_data_recrive(&go_8010_recv[RIGHT_IN_MOTOR], RxBuffer[1]);
            }
        }
        else if (RxBuffer[1][2] == go_8010_send[RIGHT_OUT_MOTOR].id)
        {
            for (int i = 77; i >= 74; --i)
            {
                CRC_32 <<= 8;
                CRC_32 += RxBuffer[1][i];
            }
            if (CRC_32 == crc32_core((uint32_t *)RxBuffer[1], 18))
            {
                // detect_hook(CHASSIS_A1_4_TOE);
                unitree_data_recrive(&go_8010_recv[RIGHT_OUT_MOTOR], RxBuffer[1]);
            }
        }
        __HAL_UART_CLEAR_IDLEFLAG(&huart3);
    }
    HAL_UART_IRQHandler(&huart3);
}

void unitree_motor_send_data(MOTOR_send *motor, uint8_t motor_position)
{
    if (motor == NULL)
    {
        return;
    }
    motor->motor_send_data.head.start[0] = 0xFE;
    motor->motor_send_data.head.start[1] = 0xEE;
    motor->motor_send_data.head.motorID = motor->id;

    motor->motor_send_data.Mdata.mode = motor->mode;
    motor->motor_send_data.Mdata.ModifyBit = 0xFF;
    motor->motor_send_data.Mdata.T = motor->T * 256;
    motor->motor_send_data.Mdata.W = motor->W * 128.0f * REDUCTION_RATIO;
    motor->motor_send_data.Mdata.Pos = (int32_t)(motor->Pos * 16384.0f / (2.0f * PI) * REDUCTION_RATIO);
    motor->motor_send_data.Mdata.K_P = motor->K_P * 2048;
    motor->motor_send_data.Mdata.K_W = motor->K_W * 1048;
    motor->motor_send_data.CRCdata.u32 = crc32_core((uint32_t *)motor, 7);

    memcpy(MOTOR_SEND_BUF[motor_position], &motor->motor_send_data, sizeof(motor->motor_send_data));

    HAL_UART_Transmit_DMA(motor->rs485_bus, MOTOR_SEND_BUF[motor_position], 34);
}

void extract_data(MOTOR_recv *motor)
{
    if (motor == NULL)
    {
        return;
    }
    motor->motor_id = motor->motor_recv_data.head.motorID;
    motor->mode = motor->motor_recv_data.Mdata.mode;
    motor->Temp = motor->motor_recv_data.Mdata.Temp / 256.0f;
    if (motor->motor_id == 0)
    {
        motor->T = motor->motor_recv_data.Mdata.T / 256.0f * REDUCTION_RATIO;
    }
    else if (motor->motor_id == 1)
    {
        motor->T = -motor->motor_recv_data.Mdata.T / 256.0f * REDUCTION_RATIO;
    }
    motor->W = motor->motor_recv_data.Mdata.W / 128.0f / REDUCTION_RATIO;
    motor->Acc = motor->motor_recv_data.Mdata.Acc / REDUCTION_RATIO;
    motor->Pos = (float)(motor->motor_recv_data.Mdata.Pos) / 16384.0f * (2 * PI) / REDUCTION_RATIO;
    motor->LW = motor->motor_recv_data.Mdata.LW;
}

void unitree_data_recrive(MOTOR_recv *motor, uint8_t RxBuffer[78])
{
    memcpy(&motor->motor_recv_data, RxBuffer, 78 * sizeof(uint8_t));
    extract_data(motor);
}
