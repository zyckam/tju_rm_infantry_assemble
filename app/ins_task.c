#include "ins_task.h"
#include "controller.h"
#include "cmsis_os.h"
#include "QuaternionEKF.h"
// #include "bsp_PWM.h"
#include "BMI088driver.h"
// #include "arm_math.h"

INS_t INS;
IMU_Param_t IMU_Param;
// PID_t TempCtrl = {0};

uint8_t ins_ok_flag;

const fp32 xb[3] = {1, 0, 0};
const fp32 yb[3] = {0, 1, 0};
const fp32 zb[3] = {0, 0, 1};
fp32 INS_angle[3] = {0, 0, 0};

uint32_t INS_DWT_Count = 0;
fp32 dwt_period_ins = 0, t = 0;

fp32 dwt_code_ins = 0;
static uint32_t dwt_code_count = 0;

fp32 RefTemp = 40;

static void IMU_Param_Correction(IMU_Param_t *param, fp32 gyro[3], fp32 accel[3]);
extern QueueHandle_t print_queue;
extern QueueHandle_t log_queue;
ITCM void INS_Init(void)
{
    IMU_Param.scale[X] = 1;
    IMU_Param.scale[Y] = 1;
    IMU_Param.scale[Z] = 1;
    IMU_Param.Yaw = 0;
    IMU_Param.Pitch = 0;
    IMU_Param.Roll = 0;
    IMU_Param.flag = 1;
    IMU_QuaternionEKF_Init(10, 0.001, 10000000, 1, 0);
    vTaskDelay(100);
    // PID_Init(&TempCtrl, 90, 1, 0, 10, 3, 0.0f, 0, 0, 0, 0, 0, 0);
    // HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);

    INS.AccelLPF = 0.0085;

    dwt_period_ins = DWT_GetDeltaT(&INS_DWT_Count);
    DWT_Delay(0.001f);
}
ITCM void ins_task(void const *argument)
{
    ADD_PRINT("into ins_task~\n");
    static uint32_t count = 0;
    const fp32 gravity[3] = {0, 0, 9.81f};
    INS_Init();
    uint32_t system_clock_imu = osKernelSysTick();
    ADD_LOG("ins_task finish init\n");
    while (1)
    {

        // taskENTER_CRITICAL();
        DWT_GetDeltaT(&dwt_code_count);
        dwt_period_ins = DWT_GetDeltaT(&INS_DWT_Count);
        t += dwt_period_ins;

        if (t > 1.5)
            ins_ok_flag = 1;

        if ((count % 1) == 0)
        {
            BMI088_Read(&BMI088);
            INS.Accel[X] = BMI088.Accel[X];
            INS.Accel[Y] = BMI088.Accel[Y];
            INS.Accel[Z] = BMI088.Accel[Z];
            INS.Gyro[X] = BMI088.Gyro[X];
            INS.Gyro[Y] = BMI088.Gyro[Y];
            INS.Gyro[Z] = BMI088.Gyro[Z];

            IMU_Param_Correction(&IMU_Param, INS.Gyro, INS.Accel);
            INS.atanxz = -atan2f(INS.Accel[X], INS.Accel[Z]) * 180 / PI;
            INS.atanyz = atan2f(INS.Accel[Y], INS.Accel[Z]) * 180 / PI;

            IMU_QuaternionEKF_Update(INS.Gyro[X], INS.Gyro[Y], INS.Gyro[Z], INS.Accel[X], INS.Accel[Y], INS.Accel[Z], dwt_period_ins);

            memcpy(INS.q, QEKF_INS.q, sizeof(QEKF_INS.q));

            BodyFrameToEarthFrame(xb, INS.xn, INS.q);
            BodyFrameToEarthFrame(yb, INS.yn, INS.q);
            BodyFrameToEarthFrame(zb, INS.zn, INS.q);

            fp32 gravity_b[3];
            EarthFrameToBodyFrame(gravity, gravity_b, INS.q);
            for (uint8_t i = 0; i < 3; i++)
                INS.MotionAccel_b[i] = (INS.Accel[i] - gravity_b[i]) * dwt_period_ins / (INS.AccelLPF + dwt_period_ins) + INS.MotionAccel_b[i] * INS.AccelLPF / (INS.AccelLPF + dwt_period_ins);

            BodyFrameToEarthFrame(INS.MotionAccel_b, INS.MotionAccel_n, INS.q);

            INS.Yaw = QEKF_INS.Yaw;
            INS.Pitch = QEKF_INS.Pitch;
            INS.Roll = QEKF_INS.Roll;
            INS.YawTotalAngle = QEKF_INS.YawTotalAngle;

            INS_angle[0] = INS.Yaw / 57.295779513f;
            INS_angle[1] = INS.Pitch / 57.295779513f;
            INS_angle[2] = INS.Roll / 57.295779513f;
        }

        if ((count % 60000) == 0)
        {
            ADD_LOG("MIN++\n");
            // IMU_Temperature_Ctrl();
        }
        count++;
        dwt_code_ins = DWT_GetDeltaT(&dwt_code_count);
        // taskEXIT_CRITICAL();
        vTaskDelayUntil(&system_clock_imu, 1);
    }
}

// void QuaternionUpdate(fp32 *q, fp32 gx, fp32 gy, fp32 gz, fp32 dwt_period_ins)
// {
//     float qa, qb, qc;

//     gx *= 0.5f * dwt_period_ins;
//     gy *= 0.5f * dwt_period_ins;
//     gz *= 0.5f * dwt_period_ins;
//     qa = q[0];
//     qb = q[1];
//     qc = q[2];
//     q[0] += (-qb * gx - qc * gy - q[3] * gz);
//     q[1] += (qa * gx + qc * gz - q[3] * gy);
//     q[2] += (qa * gy - qb * gz + q[3] * gx);
//     q[3] += (qa * gz + qb * gy - qc * gx);
// }

// void QuaternionToEularAngle(fp32 *q, fp32 *Yaw, fp32 *Pitch, fp32 *Roll)
// {
//     *Yaw = atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]), 2.0f * (q[0] * q[0] + q[1] * q[1]) - 1.0f) * 57.295779513f;
//     *Pitch = atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]), 2.0f * (q[0] * q[0] + q[3] * q[3]) - 1.0f) * 57.295779513f;
//     *Roll = asinf(2.0f * (q[0] * q[2] - q[1] * q[3])) * 57.295779513f;
// }

// void EularAngleToQuaternion(fp32 Yaw, fp32 Pitch, fp32 Roll, fp32 *q)
// {
//     float cosPitch, cosYaw, cosRoll, sinPitch, sinYaw, sinRoll;
//     Yaw /= 57.295779513f;
//     Pitch /= 57.295779513f;
//     Roll /= 57.295779513f;
//     cosPitch = arm_cos_f32(Pitch / 2);
//     cosYaw = arm_cos_f32(Yaw / 2);
//     cosRoll = arm_cos_f32(Roll / 2);
//     sinPitch = arm_sin_f32(Pitch / 2);
//     sinYaw = arm_sin_f32(Yaw / 2);
//     sinRoll = arm_sin_f32(Roll / 2);
//     q[0] = cosPitch * cosRoll * cosYaw + sinPitch * sinRoll * sinYaw;
//     q[1] = sinPitch * cosRoll * cosYaw - cosPitch * sinRoll * sinYaw;
//     q[2] = sinPitch * cosRoll * sinYaw + cosPitch * sinRoll * cosYaw;
//     q[3] = cosPitch * cosRoll * sinYaw - sinPitch * sinRoll * cosYaw;
// }
ITCM void BodyFrameToEarthFrame(const fp32 *vecBF, fp32 *vecEF, fp32 *q)
{
    vecEF[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vecBF[0] +
                       (q[1] * q[2] - q[0] * q[3]) * vecBF[1] +
                       (q[1] * q[3] + q[0] * q[2]) * vecBF[2]);

    vecEF[1] = 2.0f * ((q[1] * q[2] + q[0] * q[3]) * vecBF[0] +
                       (0.5f - q[1] * q[1] - q[3] * q[3]) * vecBF[1] +
                       (q[2] * q[3] - q[0] * q[1]) * vecBF[2]);

    vecEF[2] = 2.0f * ((q[1] * q[3] - q[0] * q[2]) * vecBF[0] +
                       (q[2] * q[3] + q[0] * q[1]) * vecBF[1] +
                       (0.5f - q[1] * q[1] - q[2] * q[2]) * vecBF[2]);
}
ITCM void EarthFrameToBodyFrame(const fp32 *vecEF, fp32 *vecBF, fp32 *q)
{
    vecBF[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vecEF[0] +
                       (q[1] * q[2] + q[0] * q[3]) * vecEF[1] +
                       (q[1] * q[3] - q[0] * q[2]) * vecEF[2]);

    vecBF[1] = 2.0f * ((q[1] * q[2] - q[0] * q[3]) * vecEF[0] +
                       (0.5f - q[1] * q[1] - q[3] * q[3]) * vecEF[1] +
                       (q[2] * q[3] + q[0] * q[1]) * vecEF[2]);

    vecBF[2] = 2.0f * ((q[1] * q[3] + q[0] * q[2]) * vecEF[0] +
                       (q[2] * q[3] - q[0] * q[1]) * vecEF[1] +
                       (0.5f - q[1] * q[1] - q[2] * q[2]) * vecEF[2]);
}
static void IMU_Param_Correction(IMU_Param_t *param, fp32 gyro[3], fp32 accel[3])
{
    static fp32 lastYawOffset, lastPitchOffset, lastRollOffset;
    static fp32 c_11, c_12, c_13, c_21, c_22, c_23, c_31, c_32, c_33;
    float cosPitch, cosYaw, cosRoll, sinPitch, sinYaw, sinRoll;

    if (fabsf(param->Yaw - lastYawOffset) > 0.001f ||
        fabsf(param->Pitch - lastPitchOffset) > 0.001f ||
        fabsf(param->Roll - lastRollOffset) > 0.001f || param->flag)
    {
        cosYaw = arm_cos_f32(param->Yaw / 57.295779513f);
        cosPitch = arm_cos_f32(param->Pitch / 57.295779513f);
        cosRoll = arm_cos_f32(param->Roll / 57.295779513f);
        sinYaw = arm_sin_f32(param->Yaw / 57.295779513f);
        sinPitch = arm_sin_f32(param->Pitch / 57.295779513f);
        sinRoll = arm_sin_f32(param->Roll / 57.295779513f);

        c_11 = cosYaw * cosRoll + sinYaw * sinPitch * sinRoll;
        c_12 = cosPitch * sinYaw;
        c_13 = cosYaw * sinRoll - cosRoll * sinYaw * sinPitch;
        c_21 = cosYaw * sinPitch * sinRoll - cosRoll * sinYaw;
        c_22 = cosYaw * cosPitch;
        c_23 = -sinYaw * sinRoll - cosYaw * cosRoll * sinPitch;
        c_31 = -cosPitch * sinRoll;
        c_32 = sinPitch;
        c_33 = cosPitch * cosRoll;
        param->flag = 0;
    }
    fp32 gyro_temp[3];
    for (uint8_t i = 0; i < 3; i++)
        gyro_temp[i] = gyro[i] * param->scale[i];

    gyro[X] = c_11 * gyro_temp[X] +
              c_12 * gyro_temp[Y] +
              c_13 * gyro_temp[Z];
    gyro[Y] = c_21 * gyro_temp[X] +
              c_22 * gyro_temp[Y] +
              c_23 * gyro_temp[Z];
    gyro[Z] = c_31 * gyro_temp[X] +
              c_32 * gyro_temp[Y] +
              c_33 * gyro_temp[Z];

    fp32 accel_temp[3];
    for (uint8_t i = 0; i < 3; i++)
        accel_temp[i] = accel[i];

    accel[X] = c_11 * accel_temp[X] +
               c_12 * accel_temp[Y] +
               c_13 * accel_temp[Z];
    accel[Y] = c_21 * accel_temp[X] +
               c_22 * accel_temp[Y] +
               c_23 * accel_temp[Z];
    accel[Z] = c_31 * accel_temp[X] +
               c_32 * accel_temp[Y] +
               c_33 * accel_temp[Z];

    lastYawOffset = param->Yaw;
    lastPitchOffset = param->Pitch;
    lastRollOffset = param->Roll;
}

extern const fp32 *get_gyro_data_point(void)
{
    return INS.Gyro;
}
extern const fp32 *get_accel_data_point(void)
{
    return INS.Accel;
}
const fp32 *get_angle_data_point(void)
{
    return INS_angle;
}

// void IMU_Temperature_Ctrl(void)
// {
//     PID_Calculate(&TempCtrl, BMI088.Temperature, RefTemp);

//     TIM_Set_PWM(&htim3, TIM_CHANNEL_4, float_constrain(float_rounding(TempCtrl.Output), 0, 1999));
// }
