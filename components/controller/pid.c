/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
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
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */
#include "user_lib.h"
#include "bsp_dwt.h"
#include "math.h"
#include "pid.h"


#define LimitMax(input, max)   \
    {                          \
        if (input > max)       \
        {                      \
            input = max;       \
        }                      \
        else if (input < -max) \
        {                      \
            input = -max;      \
        }                      \
    }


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
void PID_init(pid_type_def *pid,fp32 kp,fp32 ki,fp32 kd,fp32 max_out,fp32 max_iout,uint16_t ols_order)
{
    if (pid == NULL)
    {
        return;
    }

    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->max_out = max_out;
    pid->max_iout = max_iout;

    pid->error = 0.0f;
		pid->last_error = 0.0f;
		pid->Pout  = 0.0f;
		pid->Iout  = 0.0f;
		pid->Dout  = 0.0f;
		pid->out   = 0.0f;
		
    // 最小二乘提取信号微分初始化
    // differential signal is distilled by OLS
    pid->OLS_Order = ols_order;
    OLS_Init(&pid->OLS, ols_order);

    // DWT定时器计数变量清零
    // reset DWT Timer count counter
    pid->DWT_CNT = 0;		
}

/**
  * @brief          pid计算
  * @param[out]     pid: PID结构数据指针
  * @param[in]      ref: 反馈数据
  * @param[in]      set: 设定值
  * @retval         pid输出
  */
fp32 PID_calc(pid_type_def *pid, fp32 fdb, fp32 set)
{
    if (pid == NULL)
    {
        return 0.0f;
    }
		
		pid->dt = DWT_GetDeltaT((void *)&pid->DWT_CNT);
		
    pid->set = set;
    pid->fdb = fdb;
    pid->error = set - fdb;

		pid->Pout  = pid->Kp * pid->error;
		pid->Iout += pid->Ki * pid->error * pid->dt;
		if (pid->OLS_Order > 2)
				pid->Dout = pid->Kd * OLS_Derivative(&pid->OLS, pid->dt, pid->error);
		else
				pid->Dout = pid->Kd * (pid->error - pid->last_error) / pid->dt;
		
		LimitMax(pid->Iout, pid->max_iout);
		pid->out = pid->Pout + pid->Iout + pid->Dout;
		LimitMax(pid->out, pid->max_out);

    pid->last_error = pid->error;		
		
    return pid->out;
}

//PD控制器
void PD_init(pd_type_def *pd,fp32 kp,fp32 kd,fp32 max_out)
{
    if (pd == NULL)
    {
        return;
    }

    pd->Kp = kp;
    pd->Kd = kd;
    pd->max_out = max_out;

		pd->error = 0.0f;
		pd->derror = 0.0f;
		pd->Pout  = 0.0f;
		pd->Dout  = 0.0f;
		pd->out   = 0.0f;
		
}
//PD计算
fp32 PD_calc(pd_type_def *pd, fp32 fdb, fp32 set, fp32 dfdb, fp32 dset)
{
    if (pd == NULL)
    {
        return 0.0f;
    }
	
    pd->set = set;
    pd->fdb = fdb;
    pd->error = set - fdb;
    pd->dset = dset;
    pd->dfdb = dfdb;
    pd->derror = dset - dfdb;

	pd->Pout  = pd->Kp * pd->error;
	pd->Dout  = pd->Kd * pd->derror;
	pd->out = pd->Pout + pd->Dout;
    return pd->out;
}


/**
  * @brief          pid计算
  * @param[out]     pid: PID结构数据指针
  * @param[in]      ref: 反馈数据
  * @param[in]      set: 设定值
  * @retval         pid输出
  */
fp32 PID_calc_2(pid_type_def *pid, fp32 fdb, fp32 set)
{
    if (pid == NULL)
    {
        return 0.0f;
    }
		
		pid->dt = DWT_GetDeltaT((void *)&pid->DWT_CNT);
		
    pid->set = set;
    pid->fdb = fdb;
    pid->error = rad_format(set - fdb);
		
		pid->Pout  = pid->Kp * pid->error;
		pid->Iout += pid->Ki * pid->error * pid->dt;
		if (pid->OLS_Order > 2)
				pid->Dout = pid->Kd * OLS_Derivative(&pid->OLS, pid->dt, pid->error);
		else
				pid->Dout = pid->Kd * (pid->error - pid->last_error) / pid->dt;
		
		LimitMax(pid->Iout, pid->max_iout);
		pid->out = pid->Pout + pid->Iout + pid->Dout;
		LimitMax(pid->out, pid->max_out);

    pid->last_error = pid->error;		
		
    return pid->out;
}


//非线性反馈函数
fp32 fal(fp32 x,fp32 a,fp32 delta)
{	
		// fal函数
	   fp32 y;
	   if(fabs(x) <= delta)//abs()函数为取绝对值或者复数的幅值
		 {
			 y = x /pow(delta,(1-a));
		 }
		 else
		 {
			 y = sign(x) * (pow(fabs(x),a)); //sign()为符号函数end
		 }
		 return y;
}
