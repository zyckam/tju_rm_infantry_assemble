#ifndef TJC_HMI_TASK_H
#define TJC_HMI_TASK_H
typedef enum
{
    M1_HEAT = 0,
    M2_HEAT,
    M3_HEAT,
    M4_HEAT,
    M5_HEAT,
    M6_HEAT,
    M7_HEAT,
    M8_HEAT,
    CAP_ERROR,
    POWER_ERROR,
    FDCAN1_BUSOFF,
    FDCAN2_BUSOFF,
    FDCAN3_BUSOFF,
    NAN_IMU,
} log_type_e;
// Your declarations and code here
void hmi_task(void const *argument);
#endif // TJC_HMI_TASK_H