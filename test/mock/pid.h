/*
 * 测试用的 pid.h — 直接复制自 components/controller/pid.h
 * 需要和实际使用的 pid.h 保持完全一致，确保测试的是同一份代码
 */
#ifndef __PID_H
#define __PID_H
#include "stdint.h"
enum PID_MODE
{
  PID_POSITION = 0,
  PID_DELTA
};

typedef struct
{
  uint8_t mode;

  float Kp;
  float Ki;
  float Kd;

  float max_out;
  float max_iout;

  float set;
  float fdb;

  float out;
  float Pout;
  float Iout;
  float Dout;
  float Dbuf[3];
  float error[3];

} pid_type_def;

extern void PID_init(pid_type_def *pid, uint8_t mode, const float PID[3], float max_out, float max_iout);
extern float PID_calc(pid_type_def *pid, float ref, float set);
extern void PID_clear(pid_type_def *pid);
extern float circle_PID_calc(pid_type_def *pid, float ref, float set);
#endif
