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

#define h723_x INS_angle[1]
#define h723_y INS_angle[2]
#define h723_z INS_angle[0]

#define X 0
#define Y 1
#define Z 2

#define PITCH_ADDR Y
#define ROLL_ADDR X
#define YAW_ADDR Z

#define INS_TASK_PERIOD 1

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

void ins_task(void const *argument);
#endif
