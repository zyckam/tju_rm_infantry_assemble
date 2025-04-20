#ifndef UNITREE_MOTOR_H
#define UNITREE_MOTOR_H
#include "stdint.h"
#include "usart.h"
#include "fdcan_task.h"
typedef int16_t q15_t;

// #define RS485_RxMode1() (HAL_GPIO_WritePin(USART2_DE_GPIO_Port, USART2_DE_Pin, GPIO_PIN_RESET))
// #define RS485_TxMode1() (HAL_GPIO_WritePin(USART2_DE_GPIO_Port, USART2_DE_Pin, GPIO_PIN_SET))

// #define RS485_RxMode2() (HAL_GPIO_WritePin(USART3_DE_GPIO_Port, USART3_DE_Pin, GPIO_PIN_RESET))
// #define RS485_TxMode2() (HAL_GPIO_WritePin(USART3_DE_GPIO_Port, USART3_DE_Pin, GPIO_PIN_SET))

#define REDUCTION_RATIO 6.33f
#define CriticalVelocity (1.5f)
#define CriticalTorque 0.01f

#define StartupTorque 0.000005f // 0.070f//60

#define CHUAN_FORWARD_JOINT1_3 0.5f
#define LEFT_OUT_MOTOR 0  // ����
#define LEFT_IN_MOTOR 1   // С��
#define RIGHT_OUT_MOTOR 2 // ����
#define RIGHT_IN_MOTOR 3  // С��
#pragma pack(1)           // 设置内存对齐为：1字节对齐
/**
 * @brief 电机模式控制信息
 *
 */
typedef struct
{
    uint8_t id : 4;      // 电机ID: 0,1...,13,14 15表示向所有电机广�???数据(此时无返�???)
    uint8_t status : 3;  // 工作模式: 0.锁定 1.FOC�???�??? 2.编码器校�??? 3.保留
    uint8_t reserve : 1; // 保留�???
} RIS_Mode_t;            // 控制模式 1Byte

/**
 * @brief 电机状态控制信�???
 *
 */
typedef struct
{
    int16_t tor_des; // 期望关节输出�???�??? unit: N.m      (q8)
    int16_t spd_des; // 期望关节输出速度 unit: rad/s    (q8)
    int32_t pos_des; // 期望关节输出位置 unit: rad      (q15)
    int16_t k_pos;   // 期望关节刚度系数 unit: -1.0-1.0 (q15)
    int16_t k_spd;   // 期望关节阻尼系数 unit: -1.0-1.0 (q15)

} RIS_Comd_t; // 控制参数 12Byte

/**
 * @brief 电机状态反馈信�???
 *
 */
typedef struct
{
    int16_t torque;      // 实际关节输出�???�??? unit: N.m     (q8)
    int16_t speed;       // 实际关节输出速度 unit: rad/s   (q8)
    int32_t pos;         // 实际关节输出位置 unit: rad     (q15)
    int8_t temp;         // 电机温度: -128~127°C
    uint8_t MError : 3;  // 电机错�??标识: 0.正常 1.过热 2.过流 3.过压 4.编码器故�??? 5-7.保留
    uint16_t force : 12; // 足�??气压传感器数�??? 12bit (0-4095)
    uint8_t none : 1;    // 保留�???
} RIS_Fbk_t;             // 状态数�??? 11Byte

/**
 * @brief 控制数据包格�???
 *
 */
typedef struct
{
    uint8_t head[2]; // 包头         2Byte
    RIS_Mode_t mode; // 电机控制模式  1Byte
    RIS_Comd_t comd; // 电机期望数据 12Byte
    uint16_t CRC16;  // CRC          2Byte

} RIS_ControlData_t; // 主机控制命令     17Byte

/**
 * @brief 电机反�?�数�???包格�???
 *
 */
typedef struct
{
    uint8_t head[2]; // 包头         2Byte
    RIS_Mode_t mode; // 电机控制模式  1Byte
    RIS_Fbk_t fbk;   // 电机反�?�数�??? 11Byte
    uint16_t CRC16;  // CRC          2Byte

} RIS_MotorData_t; // 电机返回数据     16Byte
#pragma pack()     // 取消指定对齐，恢复缺省�?�齐

/// @brief 电机反�?�结构体
typedef struct
{
    UART_HandleTypeDef *rs485_bus;
    float init_pos_offset;

    unsigned char motor_id; // 电机ID
    unsigned char mode;     // 0:空闲 1:FOC控制 2:电机标定
    int Temp;               // 温度
    int MError;             // 错�??�???
    float T;                // 当前实际电机输出力矩(电机�???�???的力�???)(Nm)
    float W;                // 当前实际电机速度(电机�???�???的速度)(rad/s)
    float Pos;              // 当前电机位置(rad)
    int correct;            // 接收数据�???否完�???(1完整�???0不完�???)
    int footForce;          // 足�??力传感器原�?�数�???
    uint32_t period_count;
    float period_time; // 反�?�结构体内存时间�???(ms)
    uint16_t calc_crc;
    uint32_t timeout;                // 通�??超时 数量
    uint32_t bad_msg;                // CRC校验错�?? 数量
    RIS_MotorData_t motor_recv_data; // 电机接收数据结构�???

} MotorData_t;
/// @brief 电机指令结构�???
typedef struct
{
    UART_HandleTypeDef *rs485_bus;
    MotorData_t *motor_rx;
    unsigned short id;   // 电机ID�???15代表广播数据�???
    unsigned short mode; // 0:空闲 1:FOC控制 2:电机标定
    float T;             // 期望关节的输出力�???(电机�???�???的力�???)(Nm)
    float W;             // 期望关节速度(电机�???�???的速度)(rad/s)
    float Pos;           // 期望关节位置(rad)
    float K_P;           // 关节刚度系数(0-25.599)
    float K_W;           // 关节速度系数(0-25.599)

    RIS_ControlData_t motor_send_data;

} MotorCmd_t;
#if defined(DM_8009P_USED)

#elif defined(GO_8010_USED)
extern MotorCmd_t GO_8010_send[4];
extern uint8_t RxBuffer[2][32];
extern MotorData_t GO_8010_recv[4];
#endif
void unitree_motor_send_data(MotorCmd_t *motor_s);
void extract_data(MotorData_t *motor_r);
void rs485_uart_init(void);
float Joint_Friction_Compensation(float torque, float forward_torque);
#endif
