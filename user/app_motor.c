#include "app_motor.h"
#include "pid.h"
#include "task.h"
#include "app_encoder.h"
#include "app_pwm.h"
#include "app_bat.h"
#include "app_telemetry.h"

/* Latched until MCU reset. Watch motor_trip in Keil: 1=A, 2=B, 3=both. */
static volatile uint8_t motor_trip;
static PID_Typedef motor_left_pid;
static PID_Typedef motor_right_pid;
static enum { MOTOR_OFF, MOTOR_WAIT_CONTROL, MOTOR_RUNNING } motor_state;

// 初始化左右两个电机的pid
void App_Motor_Init(void)
{
    PID_Init(&motor_left_pid, 0.5f, 7.0f, 0); // 初始化左电机PID参数
    PID_Init(&motor_right_pid, 0.5f, 7.0f, 0); // 初始化右电机PID参数
    PID_LimitConfig(&motor_left_pid, +8.4f, -8.4f); // 配置左电机PID输出限制
    PID_LimitConfig(&motor_right_pid, +8.4f, -8.4f); // 配置右电机PID输出限制
    App_Motor_Cmd(0);
}

// 电机调速系统的进程函数
void App_Motor_Proc(void)
{
    PERIODIC(1); //1ms 执行一次
    float left_speed = App_Encoder_GetSpeed_L(); //左电机的角速度
    float right_speed = App_Encoder_GetSpeed_R(); //右电机的角速度
    // 将电压UA设置到电机两端
    float battery_voltage = App_bat_Get(); //获取电池电压
    float left_output = 0.0f, right_output = 0.0f;
    float duty_left = 0.0f, duty_right = 0.0f;
    uint8_t driving = motor_state == MOTOR_RUNNING && battery_voltage > 0.0f;
    if (driving)
    {
        PID_LimitConfig(&motor_left_pid, +battery_voltage, -battery_voltage);
        PID_LimitConfig(&motor_right_pid, +battery_voltage, -battery_voltage);
        left_output = PID_Compute(&motor_left_pid, left_speed);
        right_output = PID_Compute(&motor_right_pid, right_speed);
        duty_left = left_output / battery_voltage * 100.0f;
        duty_right = right_output / battery_voltage * 100.0f;
    }
    App_PWM_Set_L(duty_left);
    App_PWM_Set_R(duty_right);

    // 待机时 PID 时间戳不更新，仍按电机任务周期采集数据。
    TelemetryFrame *t = App_Telemetry_Motor(driving ? (uint32_t)motor_left_pid.last_time : GetTick());
    if (t) {
        t->motor_l = left_speed; t->motor_r = right_speed;
        t->battery = battery_voltage;
        t->pwm_l = duty_left; t->pwm_r = duty_right;
        t->volt_l = left_output; t->volt_r = right_output;
        t->target_l = motor_left_pid.setpoint; t->target_r = motor_right_pid.setpoint;
        t->err_l = motor_left_pid.last_error; t->err_r = motor_right_pid.last_error;
        t->sum_l = motor_left_pid.error_int_k_1; t->sum_r = motor_right_pid.error_int_k_1;
        t->flags = 0;
        if (driving) {
            if (left_output >= battery_voltage || left_output <= -battery_voltage) t->flags |= 4;
            if (right_output >= battery_voltage || right_output <= -battery_voltage) t->flags |= 8;
        }
    }
}

uint8_t App_Motor_IsRequested(void)
{
    return motor_state != MOTOR_OFF;
}

// 两个新目标都写好才允许拉高 STBY，此时两路 PWM 仍为零。
void App_Motor_SetSpeeds(float left, float right)
{
    if (motor_state == MOTOR_OFF) return;
    PID_ChangeSP(&motor_left_pid, left);
    PID_ChangeSP(&motor_right_pid, right);
    if (motor_state == MOTOR_WAIT_CONTROL)
    {
        App_PWM_Cmd(1);
        motor_state = MOTOR_RUNNING;
    }
}

void App_Motor_Cmd(uint8_t On)
{
    App_PWM_Cmd(0);
    App_PWM_Set_L(0.0f);
    App_PWM_Set_R(0.0f);
    PID_Reset(&motor_left_pid);
    PID_Reset(&motor_right_pid);
    PID_ChangeSP(&motor_left_pid, 0.0f);
    PID_ChangeSP(&motor_right_pid, 0.0f);
    motor_state = (On && !motor_trip) ? MOTOR_WAIT_CONTROL : MOTOR_OFF;
}

void App_Motor_Trip(uint8_t cause)
{
    motor_trip |= cause;
    App_Motor_Cmd(0);
}



