#ifndef PID_H
#define PID_H

#include "stm32f10x.h"
// pid 控制器中的参数结构体
typedef struct {
    float Kp; // 比例系数
    float Ki; // 积分系数
    float Kd; // 微分系数
    float setpoint; // 目标值
    float last_error; // 上一次误差值error[k-1]
    uint64_t last_time; // 上一次计算时间 t[k-1]
    float error_int_k_1; // 上一次积分值 [k-1]

    float upper_limit; // 输出上限
    float lower_limit; // 输出下限
} PID_Typedef;
// 初始化pid
void PID_Init(PID_Typedef *pid,float Kp, float Ki, float Kd);
// 改变设定值SP
void PID_ChangeSP(PID_Typedef *pid, float SP);
// 计算pid输出
float PID_Compute(PID_Typedef *pid, float FB);
// 配置pid阈值的大小
void PID_LimitConfig(PID_Typedef *pid, float upper_limit, float lower_limit);
// pid复位
void PID_Reset(PID_Typedef *pid);

#endif
