#include "pid.h"
#include "delay.h"
// 对pid控制器进行初始化
void PID_Init(PID_Typedef *pid,float Kp, float Ki, float Kd)
{
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
    pid->setpoint = 0.0f;
    pid->last_error = 0.0f;
    pid->last_time = 0.0f;
    pid->error_int_k_1 = 0.0f;
    pid->upper_limit = 3.4e+38f;
    pid->lower_limit = -3.4e+38f; 
}
void PID_LimitConfig(PID_Typedef *pid, float upper_limit, float lower_limit)
{
    pid->upper_limit = upper_limit;
    pid->lower_limit = lower_limit;
}
// 改变设定值SP
void PID_ChangeSP(PID_Typedef *pid, float SP)
{
    pid->setpoint = SP;
}
// 执行一次pid运算
// FB代表反馈的值，传感器采集的实际的值
// 返回pid控制器的输出值
float PID_Compute(PID_Typedef *pid, float FB)
{
    uint64_t current_time = GetTick();
    float delta_time = (float)(current_time - pid->last_time) * 1e-3f;
    float error = pid->setpoint - FB;
    float cop = pid->Kp * error; // 比例项
    float err_dev = 0.0f;
    float err_int = 0.0f;
    if (pid->last_time != 0.0f)
    {    
        err_dev = (error - pid->last_error) / delta_time;
        err_int = pid->error_int_k_1 + (error + pid->last_error)*(delta_time) * 0.5f;
    }
    float coi = pid->Ki * err_int; // 积分项
    float cod = pid->Kd * err_dev; // 微分项
    float co = cop + coi + cod;
    
    // 更新
    pid->last_error = error;
    pid->last_time = current_time;
    pid->error_int_k_1 = err_int;

    // 积分限幅
    if (pid->error_int_k_1 > pid->upper_limit) {
        pid->error_int_k_1 = pid->upper_limit;
    } else if (pid->error_int_k_1 < pid->lower_limit) {
        pid->error_int_k_1 = pid->lower_limit;
    }

    // 限制输出
    if (co > pid->upper_limit) {
        co = pid->upper_limit;
    } else if (co < pid->lower_limit) {
        co = pid->lower_limit;
    }

    return co;
}
void PID_Reset(PID_Typedef *pid)
{
    pid->last_error = 0.0f;
    pid->last_time = 0.0f;
    pid->error_int_k_1 = 0.0f;
}

