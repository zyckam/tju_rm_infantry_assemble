#include "power_control.h"
#include "user_lib.h"
#include "Butterworth_Filter.h"
#include "calculate_task.h"
/*******************************数据定义************************************/
PowerData_t power_data;
float power_GetCurrent(float MaxUserPower);
static void power_GetPower(int16_t MotorDriveCurrent[2], int16_t MotorDriveSpeed_RPS[2],
                           int16_t MotorRubberCurrent[2], int16_t MotorRubberSpeed_RPS[2]);
void power_init(void)
{
    Butter_worth_Filter_init(&filter_user.power_ratio_bw, 10, 0.001);
    for (int i = 0; i < 2; i++)
    {
        power_data.MotorDrivePower[i].Pw_k1 = MotorDrive_PW_K1;
        power_data.MotorDrivePower[i].Pr_k2 = MotorDrive_PR_K2;
        power_data.MotorDrivePower[i].a = Motors_A;
        power_data.MotorRudderPower[i].Pw_k1 = MotorRudder_PW_K1;
        power_data.MotorRudderPower[i].Pr_k2 = MotorRudder_PR_K2;
        power_data.MotorRudderPower[i].a = Motors_A;
    }
}
float power_control(int16_t MotorDriveCurrent[2], int16_t MotorDriveSpeed_RPS[2],
                    int16_t MotorRubberCurrent[2], int16_t MotorRubberSpeed_RPS[2],
                    float MaxUserPower)
{
    power_GetPower(MotorDriveCurrent, MotorDriveSpeed_RPS, MotorRubberCurrent, MotorRubberSpeed_RPS);
    float ratio = 1;
    ratio = power_GetCurrent(MaxUserPower);
    return ratio;
}

static void power_GetPower(int16_t MotorDriveCurrent[2], int16_t MotorDriveSpeed_RPS[2],
                           int16_t MotorRubberCurrent[2], int16_t MotorRubberSpeed_RPS[2])
{
    power_data.MotorDrive_AllPin = 0;
    power_data.MotorRudder_AllPin = 0;
    for (int i = 0; i < 2; i++)
    {
        power_data.MotorDrivePower[i].MotorCurrent = MotorDriveCurrent[i];
        power_data.MotorDrivePower[i].MotorSpeed_RPS = MotorDriveSpeed_RPS[i];
        power_data.MotorRudderPower[i].MotorCurrent = MotorRubberCurrent[i];
        power_data.MotorRudderPower[i].MotorSpeed_RPS = MotorRubberSpeed_RPS[i];

        power_data.MotorDrivePower[i].Pm = CURRENT_TO_T_3508 * power_data.MotorDrivePower[i].MotorSpeed_RPS * power_data.MotorDrivePower[i].MotorCurrent;

        power_data.MotorRudderPower[i].Pm = CURRENT_TO_T_4310 * power_data.MotorRudderPower[i].MotorSpeed_RPS * power_data.MotorRudderPower[i].MotorCurrent;
        power_data.MotorDrivePower[i].Pw = power_data.MotorDrivePower[i].Pw_k1 * power_data.MotorRudderPower[i].MotorSpeed_RPS * power_data.MotorRudderPower[i].MotorSpeed_RPS;
        power_data.MotorDrivePower[i].Pr = power_data.MotorDrivePower[i].Pr_k2 * power_data.MotorDrivePower[i].MotorCurrent * power_data.MotorDrivePower[i].MotorCurrent;

        if (power_data.MotorDrivePower[i].Pm > 0) // 电机减速做的负功能被利用吗？
        {
            power_data.MotorDrivePower[i].Pin = power_data.MotorDrivePower[i].Pm + power_data.MotorDrivePower[i].Pw + power_data.MotorDrivePower[i].Pr + power_data.MotorDrivePower[i].a;
            power_data.MotorDrivePower[i].workFlag = 1; // 做正功
        }
        else
        {
            power_data.MotorDrivePower[i].Pin = power_data.MotorDrivePower[i].Pw + power_data.MotorDrivePower[i].Pr + power_data.MotorDrivePower[i].a;
            power_data.MotorDrivePower[i].workFlag = 0; // 做负功
        }
        if (power_data.MotorRudderPower[i].Pm > 0)
        {
            power_data.MotorRudderPower[i].Pin = power_data.MotorRudderPower[i].Pm; // + power_6020.w_2[i] + power_6020.t_2[i];
        }
        else
        {
            power_data.MotorRudderPower[i].Pin = 0; // power_6020.w_2[i] + power_6020.t_2[i];
        }
        power_data.MotorDrive_AllPin += power_data.MotorDrivePower[i].Pin;
        power_data.MotorRudder_AllPin += power_data.MotorRudderPower[i].Pin;
    }
}

float power_GetCurrent(float MaxUserPower)
{
    power_data.WorkPower = MaxUserPower;
    power_data.Motors_AllPin = power_data.MotorDrive_AllPin + power_data.MotorRudder_AllPin;
    if (power_data.Motors_AllPin > power_data.WorkPower)
    {
        float a = 0;
        float b = 0;
        float c = 0;

        for (int i = 0; i < 2; i++)
        {
            if (power_data.MotorDrivePower[i].workFlag == 1)
            {
                b += fabs(power_data.MotorDrivePower[i].Pm);
            }
            else
            {
                b += 0;
            }
            a += power_data.MotorDrivePower[i].Pr;
            c += power_data.MotorDrivePower[i].Pw + power_data.MotorDrivePower[i].a;
        }
        c -= power_data.WorkPower;

        power_data.Ratio = (-b + sqrt(b * b - 4 * a * c)) / (2 * a);
    }
    else
    {
        power_data.Ratio = 1;
    }
    // power_data.Ratio = Butter_worth_Filter_calc(&filter_user.power_ratio_bw, power_data.Ratio);

    VAL_LIMIT(power_data.Ratio, 0.0f, 1.0f);
    return power_data.Ratio;
}
