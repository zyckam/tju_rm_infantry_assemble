/**
 ******************************************************************************
 * @file    ins_task.h
 * @author  Wang Hongxi
 * @version V2.0.0
 * @date    2022/2/23
 * @brief
 ******************************************************************************
 * @attention
 *
 ******************************************************************************
 */
#ifndef __INS_TASK_H
#define __INS_TASK_H

#include "stdint.h"
#include "BMI088driver.h"
#include "QuaternionEKF.h"
#include "struct_typedef.h"
#include "Butterworth_Filter.h"

#define X 0
#define Y 1
#define Z 2

#define RX 0.0f
#define RY 0.0f
#define RZ 0.0f

#define N 3 // �������
// INS_angle[] 1pitch   0yaw  2roll
// Wx roll Wy yaw Wz pitch
#define PITCH INS_angle[1]
#define YAW INS_angle[0]
#define ROLL INS_angle[2]

#define INS_TASK_INIT_TIME 7 // ����ʼ���� delay һ��ʱ��

#define INS_YAW_ADDRESS_OFFSET 0
#define INS_PITCH_ADDRESS_OFFSET 1
#define INS_ROLL_ADDRESS_OFFSET 2
#define INS_GYRO_ROLL_ADDRESS_OFFSET 1
#define INS_GYRO_PITCH_ADDRESS_OFFSET 0
#define INS_GYRO_YAW_ADDRESS_OFFSET 2
#define INS_ACCEL_X_ADDRESS_OFFSET 0
#define INS_ACCEL_Y_ADDRESS_OFFSET 2
#define INS_ACCEL_Z_ADDRESS_OFFSET 1
#define INS_MAG_X_ADDRESS_OFFSET 0
#define INS_MAG_Y_ADDRESS_OFFSET 1
#define INS_MAG_Z_ADDRESS_OFFSET 2

#define INS_TASK_PERIOD 1

typedef struct
{
    fp32 x;
    fp32 y;
    fp32 z;
} vector3_t;

typedef struct
{
    vector3_t vector_dW[3];
    vector3_t vector_1[3];
    vector3_t vector_W[3];
    vector3_t vector_Rpa[3];
    vector3_t vector_2[3];
    vector3_t vector_3[3];
} vector_calc_t;

typedef struct
{
    fp32 q[4]; // ��Ԫ������ֵ

    fp32 Gyro[3];
    fp32 Accel[3];
    fp32 ang_gyro[3];
    fp32 ang_accel[3];
    fp32 ang_accelb[3];

    fp32 MotionAccel_b[3];
    fp32 MotionAccel_n[3];
    fp32 BodyAccel_n[3];
    fp32 AccelLPF;

    fp32 xn[3];
    fp32 yn[3];
    fp32 zn[3];

    fp32 atanxz;
    fp32 atanyz;

    fp32 Roll;
    fp32 Pitch;
    fp32 Yaw;
    fp32 YawTotalAngle;
} INS_t;

typedef struct
{
    uint8_t flag;

    fp32 scale[3];

    fp32 Yaw;
    fp32 Pitch;
    fp32 Roll;
} IMU_Param_t;

extern INS_t INS;
extern fp32 INS_angle[3];
extern uint8_t ins_ok_flag;

extern const fp32 *get_gyro_data_point(void);
extern const fp32 *get_accel_data_point(void);
extern const fp32 *get_angle_data_point(void);

void INS_Init(void);
extern void ins_Task(void);
void IMU_Temperature_Ctrl(void);

void QuaternionUpdate(fp32 *q, fp32 gx, fp32 gy, fp32 gz, fp32 dt);
void QuaternionToEularAngle(fp32 *q, fp32 *Yaw, fp32 *Pitch, fp32 *Roll);
void EularAngleToQuaternion(fp32 Yaw, fp32 Pitch, fp32 Roll, fp32 *q);
void BodyFrameToEarthFrame(const fp32 *vecBF, fp32 *vecEF, fp32 *q);
void EarthFrameToBodyFrame(const fp32 *vecEF, fp32 *vecBF, fp32 *q);
// void cross_product(const vector3_t *a, const vector3_t *b, vector3_t *c);

#endif
