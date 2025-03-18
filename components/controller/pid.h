/**
  ****************************(C) COPYRIGHT 2016 DJI****************************
  * @file       pid.c/h
  * @brief      pid实现函数，包括初始化，PID计算函数，
  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. 完成
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2016 DJI****************************
  */
#ifndef PID_H
#define PID_H
#include "struct_typedef.h"
#include "user_lib.h"
#define NULL 0

enum PID_MODE
{
    PID_POSITION = 0,
    PID_DELTA
};

typedef struct
{
    //PID 三参数
    fp32 Kp;
    fp32 Ki;
    fp32 Kd;

    fp32 max_out;  //最大输出
    fp32 max_iout; //最大积分输出

    fp32 set;
    fp32 fdb;
    fp32 error;
		fp32 last_error;
	
    fp32 out;
    fp32 Pout;
    fp32 Iout;
    fp32 Dout;
		
    uint16_t OLS_Order;
    Ordinary_Least_Squares_t OLS;

    uint32_t DWT_CNT;
    fp32 dt;
		
} pid_type_def;

typedef struct
{
    //PID 三参数
    fp32 Kp;
    fp32 Kd;

    fp32 max_out;  //最大输出

    fp32 set;
    fp32 fdb;
    fp32 error;
	
    fp32 dset;
    fp32 dfdb;
    fp32 derror;

	
    fp32 out;
    fp32 Pout;
    fp32 Dout;

} pd_type_def;
/**
  * @brief          pid struct data init
  * @param[out]     pid: PID结构数据指针
  * @param[in]      mode: PID_POSITION:普通PID
  *                 PID_DELTA: 差分PID
  * @param[in]      PID: 0: kp, 1: ki, 2:kd
  * @param[in]      max_out: pid最大输出
  * @param[in]      max_iout: pid最大积分输出
  * @retval         none
  */
extern void PID_init(pid_type_def *pid,fp32 kp,fp32 ki,fp32 kd,fp32 max_out,fp32 max_iout,uint16_t ols_order);

extern void PD_init(pd_type_def *pd,fp32 kp,fp32 kd,fp32 max_out);

/**
  * @brief          pid计算
  * @param[out]     pid: PID结构数据指针
  * @param[in]      ref: 反馈数据
  * @param[in]      set: 设定值
  * @retval         pid输出
  */
extern fp32 PID_calc(pid_type_def *pid, fp32 fdb, fp32 set);
extern fp32 PID_calc_2(pid_type_def *pid, fp32 fdb, fp32 set);
extern fp32 PD_calc(pd_type_def *pd, fp32 fdb, fp32 set, fp32 dfdb, fp32 dset);

extern fp32 fal(fp32 x,fp32 delta,fp32 a);

#endif
