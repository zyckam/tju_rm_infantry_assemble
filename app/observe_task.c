/**
  *********************************************************************
  * @file      observe_task.c/h
  * @brief     该任务是对机体运动速度估计，用于抑制打滑
  * @note
  * @history
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  *********************************************************************
  */

#include "observe_task.h"
#include "kalman_filter.h"
#include "cmsis_os.h"

KalmanFilter_t vaEstimateKF; // 卡尔曼滤波器结构体

float vaEstimateKF_F[4] = {1.0f, 0.001f,
                           0.0f, 1.0f}; // 状态转移矩阵，控制周期为0.001s

float vaEstimateKF_P[4] = {10.0f, 0.0f,
                           0.0f, 10.0f}; // 后验估计协方差初始值
/*过程噪声协方差，哪个越小，越不信任哪个，影响响应*/
float vaEstimateKF_Q[4] = {0.018f, 0.0f,
                           0.0f, 4.0f}; // Q矩阵初始值
/*测量噪声协方差，哪个越大，越不信任哪个，主要调这个*/
float vaEstimateKF_R[4] = {1000.0f, 0.0f,
                           0.0f, 400.0f};
// float vaEstimateKF_R[4] = {500.0f, 0.0f,
//                            0.0f, 400.0f};
float vaEstimateKF_K[4];

const float vaEstimateKF_H[4] = {1.0f, 0.0f,
                                 0.0f, 1.0f}; // 设置矩阵H为常量

void xvEstimateKF_Init(KalmanFilter_t *EstimateKF)
{
  Kalman_Filter_Init(EstimateKF, 2, 0, 2); // 状态向量2维 没有控制量 测量向量2维

  memcpy(EstimateKF->F_data, vaEstimateKF_F, sizeof(vaEstimateKF_F));
  memcpy(EstimateKF->P_data, vaEstimateKF_P, sizeof(vaEstimateKF_P));
  memcpy(EstimateKF->Q_data, vaEstimateKF_Q, sizeof(vaEstimateKF_Q));
  memcpy(EstimateKF->R_data, vaEstimateKF_R, sizeof(vaEstimateKF_R));
  memcpy(EstimateKF->H_data, vaEstimateKF_H, sizeof(vaEstimateKF_H));
}

void xvEstimateKF_Update(KalmanFilter_t *EstimateKF, float acc, float vel)
{
  memcpy(EstimateKF->Q_data, vaEstimateKF_Q, sizeof(vaEstimateKF_Q));
  memcpy(EstimateKF->R_data, vaEstimateKF_R, sizeof(vaEstimateKF_R));

  // 卡尔曼滤波器测量值更新
  EstimateKF->MeasuredVector[0] = vel; // 测量速度
  EstimateKF->MeasuredVector[1] = acc; // 测量加速度

  // 卡尔曼滤波器更新函数
  Kalman_Filter_Update(EstimateKF);
}
