#ifndef POWER_CONTROL_H
#define POWER_CONTROL_H
#include "stdint.h"
/************************************宏定义*******************************************/

#define MotorDrive_TORQUE_N_A 0.3f
#define MotorDrive_RATIO 13.733
#define MotorDrive_MAXCURRENT 16384

#define ICMD_TO_IR 0.001220703125f    // 20/16384
#define KT (0.016096f / 14 * 19)      // 电流转力矩  MotorDrive_TORQUE_N_A / MotorDrive_RATIO
#define PM_FACTOR 0.1047120418848168f // 机械功率比例系数 1/9.55
#define TORQUE_CURRENT 2.6e-5f
#define CURRENT_TO_T_3508 (2.79230285e-6f / 14 * 19) //  // ICMD_TO_IR*KT*PM_FACTOR 反馈电流转力矩
#define CURRENT_TO_T_4310 0.1f                       // 0.741

#define CAP_PROVIDE_MAX 80 // 55
#define CAP_GO_MAX 120     // 快跑
#define CAP_FIY_MAX 150

#define MotorDrive_PW_K1 3.0e-07f  // 2.81e-07f
#define MotorDrive_PR_K2 1.95e-07f // 1.95e-07f
#define MotorRudder_PW_K1 1.23e-07f
#define MotorRudder_PR_K2 0.9e-7f
#define Motors_A 2.2f

typedef struct
{

    float Pw_k1;
    float Pr_k2;
    float a;   // 静态补偿
    float Pm;  // 机械功率
    float Pw;  // 速度平方项
    float Pr;  // 力矩平方项
    float Pin; // 根据电流值计算的功率

    int16_t MotorCurrent;
    int16_t MotorSpeed_RPS;
    int16_t OutCurrent;
    uint8_t workFlag;

} MotorPower_t;

typedef struct
{
    MotorPower_t MotorDrivePower[2];
    MotorPower_t MotorRudderPower[2];
    float MotorDrive_AllPin;
    float MotorRudder_AllPin;
    float Motors_AllPin;
    float WorkPower;
    float Ratio;
} PowerData_t;
extern PowerData_t power_data;
/***********************************接口函数声明**************************************/

void power_init(void);
float power_control(int16_t MotorDriveCurrent[2], int16_t MotorDriveSpeed_RPS[2],
                    int16_t MotorRubberCurrent[2], int16_t MotorRubberSpeed_RPS[2],
                    float MaxUserPower);
#endif // POWER_CONTROL_H