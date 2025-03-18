#include "chassis_task.h"
#include "detect_task.h"
#include "bsp_rs485.h" //���ͨ��Э��
#include "arm_math.h"
#include "usart.h"
#include "dma.h"

uint8_t RxBuffer_1[78]; // HAL��ʹ�õĴ��ڽ��ջ���
uint8_t RxBuffer_2[78]; // HAL��ʹ�õĴ��ڽ��ջ���
uint32_t CRC_32 = 0;
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart6;
extern uint32_t leg_communication_is_ready[4];
uint32_t leg_count[4];

uint32_t crc32_core(uint32_t *ptr, uint32_t len) // ����CRCУ���룬����Ϊ����У������ָ�룬���ݰ�����4�ֽ�����������������ȥ��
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
	// ����1
	// ������ձ�־λ
	__HAL_UART_CLEAR_IDLEFLAG(&huart1);
	// ���������ж�
	__HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);

	// ����6
	// ������ձ�־λ
	__HAL_UART_CLEAR_IDLEFLAG(&huart6);
	// ���������ж�
	__HAL_UART_ENABLE_IT(&huart6, UART_IT_IDLE);
}

void USART1_IRQHandler(void)
{
	/* USER CODE BEGIN USART1_IRQn 0 */
	if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_IDLE))
	{
		//			HAL_UART_Receive_IT(&huart1, (uint8_t *)RxBuffer_1, 78);
		HAL_UART_Receive_DMA(&huart1, (uint8_t *)RxBuffer_1, 78);
		if (RxBuffer_1[2] == 0)
		{

			for (int i = 77; i >= 74; --i)
			{
				CRC_32 <<= 8;
				CRC_32 += RxBuffer_1[i];
			}
			if (CRC_32 == crc32_core((uint32_t *)RxBuffer_1, 18))
			{
				detect_hook(CHASSIS_A1_1_TOE);
				if (leg_count[0] >= 10)
				{
					leg_communication_is_ready[0] = 1;
					leg_count[0] = 0;
				}
				else
				{
					leg_count[0]++;
				}
				memcpy(&chassis_move.leg_motor[0].motor_recv.motor_recv_data, RxBuffer_1, 78 * sizeof(uint8_t));
				extract_data(&chassis_move.leg_motor[0].motor_recv);
			}
		}
		else if (RxBuffer_1[2] == 1)
		{

			for (int i = 77; i >= 74; --i)
			{
				CRC_32 <<= 8;
				CRC_32 += RxBuffer_1[i];
			}
			if (CRC_32 == crc32_core((uint32_t *)RxBuffer_1, 18))
			{
				detect_hook(CHASSIS_A1_2_TOE);
				if (leg_count[1] >= 10)
				{
					leg_communication_is_ready[1] = 1;
					leg_count[1] = 0;
				}
				else
				{
					leg_count[1]++;
				}
				memcpy(&chassis_move.leg_motor[1].motor_recv.motor_recv_data, RxBuffer_1, 78 * sizeof(uint8_t));
				extract_data(&chassis_move.leg_motor[1].motor_recv);
			}
		}
		__HAL_UART_CLEAR_IDLEFLAG(&huart1);
	}
	/* USER CODE END USART1_IRQn 0 */
	HAL_UART_IRQHandler(&huart1);
	/* USER CODE BEGIN USART1_IRQn 1 */

	/* USER CODE END USART1_IRQn 1 */
}

void USART6_IRQHandler(void)
{
	/* USER CODE BEGIN USART1_IRQn 0 */
	if (__HAL_UART_GET_FLAG(&huart6, UART_FLAG_IDLE))
	{
		//			HAL_UART_Receive_IT(&huart6, (uint8_t *)RxBuffer_2, 78);
		HAL_UART_Receive_DMA(&huart6, (uint8_t *)RxBuffer_2, 78);
		if (RxBuffer_2[2] == 0)
		{

			for (int i = 77; i >= 74; --i)
			{
				CRC_32 <<= 8;
				CRC_32 += RxBuffer_2[i];
			}
			if (CRC_32 == crc32_core((uint32_t *)RxBuffer_2, 18))
			{
				detect_hook(CHASSIS_A1_3_TOE);
				if (leg_count[2] >= 10)
				{
					leg_communication_is_ready[2] = 1;
					leg_count[2] = 0;
				}
				else
				{
					leg_count[2]++;
				}
				memcpy(&chassis_move.leg_motor[2].motor_recv.motor_recv_data, RxBuffer_2, 78 * sizeof(uint8_t));
				extract_data(&chassis_move.leg_motor[2].motor_recv);
			}
		}
		else if (RxBuffer_2[2] == 1)
		{

			for (int i = 77; i >= 74; --i)
			{
				CRC_32 <<= 8;
				CRC_32 += RxBuffer_2[i];
			}
			if (CRC_32 == crc32_core((uint32_t *)RxBuffer_2, 18))
			{
				detect_hook(CHASSIS_A1_4_TOE);
				if (leg_count[3] >= 10)
				{
					leg_communication_is_ready[3] = 1;
					leg_count[3] = 0;
				}
				else
				{
					leg_count[3]++;
				}
				memcpy(&chassis_move.leg_motor[3].motor_recv.motor_recv_data, RxBuffer_2, 78 * sizeof(uint8_t));
				extract_data(&chassis_move.leg_motor[3].motor_recv);
			}
		}
		__HAL_UART_CLEAR_IDLEFLAG(&huart6);
	}
	/* USER CODE END USART1_IRQn 0 */
	HAL_UART_IRQHandler(&huart6);
	/* USER CODE BEGIN USART1_IRQn 1 */

	/* USER CODE END USART1_IRQn 1 */
}

uint8_t MOTOR_SEND_BUF_0[34];
uint8_t MOTOR_SEND_BUF_1[34];
uint8_t MOTOR_SEND_BUF_2[34];
uint8_t MOTOR_SEND_BUF_3[34];

// ����1���ͺ���
void modify_and_send_data_0(MOTOR_send *motor)
{
	if (motor == NULL)
	{
		return;
	}
	// ֡ͷ��ֵ
	motor->motor_send_data.head.start[0] = 0xFE;
	motor->motor_send_data.head.start[1] = 0xEE;
	motor->motor_send_data.head.motorID = motor->id;

	// ����֡
	motor->motor_send_data.Mdata.mode = motor->mode;
	motor->motor_send_data.Mdata.ModifyBit = 0xFF;
	motor->motor_send_data.Mdata.T = motor->T * 256;
	motor->motor_send_data.Mdata.W = motor->W * 128.0f * REDUCTION_RATIO;
	motor->motor_send_data.Mdata.Pos = (int32_t)(motor->Pos * 16384.0f / (2.0f * PI) * REDUCTION_RATIO);
	motor->motor_send_data.Mdata.K_P = motor->K_P * 2048;
	motor->motor_send_data.Mdata.K_W = motor->K_W * 1048;
	// ����CRCУ����
	motor->motor_send_data.CRCdata.u32 = crc32_core((uint32_t *)motor, 7);

	memcpy(MOTOR_SEND_BUF_0, &motor->motor_send_data, sizeof(motor->motor_send_data));

	HAL_UART_Transmit_DMA(&huart1, MOTOR_SEND_BUF_0, 34);
	//		HAL_UART_Transmit(&huart1,MOTOR_SEND_BUF_0,34,2000);
}
// ����1���ͺ���
void modify_and_send_data_1(MOTOR_send *motor)
{
	if (motor == NULL)
	{
		return;
	}
	// ֡ͷ��ֵ
	motor->motor_send_data.head.start[0] = 0xFE;
	motor->motor_send_data.head.start[1] = 0xEE;
	motor->motor_send_data.head.motorID = motor->id;

	// ����֡
	motor->motor_send_data.Mdata.mode = motor->mode;
	motor->motor_send_data.Mdata.ModifyBit = 0xFF;
	motor->motor_send_data.Mdata.T = motor->T * 256;
	motor->motor_send_data.Mdata.W = motor->W * 128.0f * REDUCTION_RATIO;
	motor->motor_send_data.Mdata.Pos = (int32_t)(motor->Pos * 16384.0f / (2.0f * PI) * REDUCTION_RATIO);
	motor->motor_send_data.Mdata.K_P = motor->K_P * 2048;
	motor->motor_send_data.Mdata.K_W = motor->K_W * 1048;
	// ����CRCУ����
	motor->motor_send_data.CRCdata.u32 = crc32_core((uint32_t *)motor, 7);

	memcpy(MOTOR_SEND_BUF_1, &motor->motor_send_data, sizeof(motor->motor_send_data));

	HAL_UART_Transmit_DMA(&huart1, MOTOR_SEND_BUF_1, 34);
	//		HAL_UART_Transmit(&huart1,MOTOR_SEND_BUF_1,34,2000);
}
// ����6���ͺ���
void modify_and_send_data_2(MOTOR_send *motor)
{
	if (motor == NULL)
	{
		return;
	}
	// ֡ͷ��ֵ
	motor->motor_send_data.head.start[0] = 0xFE;
	motor->motor_send_data.head.start[1] = 0xEE;
	motor->motor_send_data.head.motorID = motor->id;

	// ����֡
	motor->motor_send_data.Mdata.mode = motor->mode;
	motor->motor_send_data.Mdata.ModifyBit = 0xFF;
	motor->motor_send_data.Mdata.T = motor->T * 256;
	motor->motor_send_data.Mdata.W = motor->W * 128.0f * REDUCTION_RATIO;
	motor->motor_send_data.Mdata.Pos = (int32_t)(motor->Pos * 16384.0f / (2.0f * PI) * REDUCTION_RATIO);
	motor->motor_send_data.Mdata.K_P = motor->K_P * 2048;
	motor->motor_send_data.Mdata.K_W = motor->K_W * 1048;
	// ����CRCУ����
	motor->motor_send_data.CRCdata.u32 = crc32_core((uint32_t *)motor, 7);

	memcpy(MOTOR_SEND_BUF_2, &motor->motor_send_data, sizeof(motor->motor_send_data));

	HAL_UART_Transmit_DMA(&huart6, MOTOR_SEND_BUF_2, 34);
	//		HAL_UART_Transmit(&huart6,MOTOR_SEND_BUF_2,34,2000);
}
// ����6���ͺ���
void modify_and_send_data_3(MOTOR_send *motor)
{
	if (motor == NULL)
	{
		return;
	}
	// ֡ͷ��ֵ
	motor->motor_send_data.head.start[0] = 0xFE;
	motor->motor_send_data.head.start[1] = 0xEE;
	motor->motor_send_data.head.motorID = motor->id;

	// ����֡
	motor->motor_send_data.Mdata.mode = motor->mode;
	motor->motor_send_data.Mdata.ModifyBit = 0xFF;
	motor->motor_send_data.Mdata.T = motor->T * 256;
	motor->motor_send_data.Mdata.W = motor->W * 128.0f * REDUCTION_RATIO;
	motor->motor_send_data.Mdata.Pos = (int32_t)(motor->Pos * 16384.0f / (2.0f * PI) * REDUCTION_RATIO);
	motor->motor_send_data.Mdata.K_P = motor->K_P * 2048;
	motor->motor_send_data.Mdata.K_W = motor->K_W * 1048;
	// ����CRCУ����
	motor->motor_send_data.CRCdata.u32 = crc32_core((uint32_t *)motor, 7);

	memcpy(MOTOR_SEND_BUF_3, &motor->motor_send_data, sizeof(motor->motor_send_data));

	HAL_UART_Transmit_DMA(&huart6, MOTOR_SEND_BUF_3, 34);
	//		HAL_UART_Transmit(&huart6,MOTOR_SEND_BUF_3,34,2000);
}

// �����յ������ݽ��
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

	//		if(fabs(motor->LW - motor->motor_recv_data.Mdata.LW/REDUCTION_RATIO) < 21.0f)
	//		{
	motor->LW = motor->motor_recv_data.Mdata.LW;
	//}
}

//  CriticalVelocity = 1.5, CriticalTorque = 0.01, StartupTorque = 0.05;
float A1_Friction_Compensation_0(MOTOR_recv *motor, float torque)
{
	if (fabsf(motor->motor_recv_data.Mdata.LW) > CriticalVelocity)
		torque += StartupTorque_0 * sign(motor->motor_recv_data.Mdata.LW);
	else if (fabsf(torque) > CriticalTorque)
		torque += StartupTorque_0 * sign(torque);
	return torque;
}
float A1_Friction_Compensation_1(MOTOR_recv *motor, float torque)
{
	if (fabsf(motor->motor_recv_data.Mdata.LW) > CriticalVelocity)
		torque += StartupTorque_1 * sign(motor->motor_recv_data.Mdata.LW);
	else if (fabsf(torque) > CriticalTorque)
		torque += StartupTorque_1 * sign(torque);
	return torque;
}

float A1_Friction_Compensation_2(MOTOR_recv *motor, float torque)
{
	if (fabsf(motor->motor_recv_data.Mdata.LW) > CriticalVelocity)
		torque += StartupTorque_2 * sign(motor->motor_recv_data.Mdata.LW);
	else if (fabsf(torque) > CriticalTorque)
		torque += StartupTorque_2 * sign(torque);
	return torque;
}
float A1_Friction_Compensation_3(MOTOR_recv *motor, float torque)
{
	if (fabsf(motor->motor_recv_data.Mdata.LW) > CriticalVelocity)
		torque += StartupTorque_3 * sign(motor->motor_recv_data.Mdata.LW);
	else if (fabsf(torque) > CriticalTorque)
		torque += StartupTorque_3 * sign(torque);
	return torque;
}
