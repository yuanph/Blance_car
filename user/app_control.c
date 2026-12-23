#include "app_control.h"
#include "app_pitch.h"
#include "app_pose.h"
#include "app_line.h"
#include "pid.h"
#include "task.h"
#include "app_mpu6050.h"
#include "qmath.h"
#include "delay.h"
#include "app_motor.h"
#include "app_encoder.h"
#include "app_telemetry.h"

// 车静止直立时的倾角。2026-12-23 实车记录为 -0.2°～+0.1°（当天早些时候是 3.3°，代码原值 3.8°）。
// 它和实际重心不符时，电机一开车就会往一侧溜：偏 3.8° 约溜 0.6 m。电池或配件挪过位置要重新测。
static const float balance_angle_rad = 0.0f * 0.0174533f;

static PID_Typedef pid_velocity;  // 速度环pid
static PID_Typedef pid_theta;     // 角度环pid
static PID_Typedef pid_theta_dot; // 角速度环pid
static PID_Typedef pid_turn;      // 转向环pid

#define g 9.81f                   // 重力加速度
#define lp 0.062                  // 平衡车轮胎到电池中心的距离，单位米
#define rw 0.032                  // 平衡车轮胎半径，单位米
// 倒立摆逆运算里“重力项”的修正系数。原公式没算电机推轮子时对车身的反向扭力，
// 车身稍一前倾轮子就追得过猛，把车身又推回去，表现为起步和刹车迟钝。
// 1.0 = 原公式。实车现在用 0.7；改回 1.0 即恢复原来的行为。
#define GRAVITY_GAIN 0.7f
// 直线起步推力：车没动时，多给的前倾角从 0 逐渐加大；车一动就撤掉。
// 固定给 1 度实车基本没效果（车身只跟上不到一半），所以改为逐渐加大。
#define START_NUDGE_MAX_DEG    4.0f // 最多多给几度。改成 0 即关闭
#define START_NUDGE_DEG_PER_S  4.0f // 每秒加几度

// 初始化平衡车控制系统
void App_Control_Init(void)
{
    PID_Init(&pid_velocity, 1.5f, 1.0f, 0.0f);         // 初始化速度环pid
    PID_Init(&pid_theta, 3.0f, 0.0f, 0.0f);            // 初始化角度环pid
    PID_Init(&pid_theta_dot, 16.0f, 10.0f, 0.0f);      // 初始化角速度环pid
    PID_Init(&pid_turn, 1.0f, 0.0f, 0.0f);               // 初始化转向环pid
    PID_LimitConfig(&pid_theta, 12.57f, -12.57f);      // 配置角度环pid输出限制
    PID_LimitConfig(&pid_theta_dot, 125.7f, -125.7f);  // 配置角速度环pid输出限制
    PID_LimitConfig(&pid_velocity, 0.5 * g, -0.5 * g); // 配置速度环pid输出限制
    PID_LimitConfig(&pid_turn, 15.0f, -15.0f);     // 配置转向环pid输出限制
}

void App_Control_SetMoveSpeed(float MoveSpeed)
{
    // 实现设置移动速度的逻辑
    // 最大行进速度 0.7 m/s
    PID_ChangeSP(&pid_velocity, MoveSpeed);
}
void App_Control_SetTurnSpeed(float TurnSpeed)
{
    // 实现设置转向速度的逻辑
    // 最大转向速度 15 rad/s
    PID_ChangeSP(&pid_turn, TurnSpeed);
}

// 直线实验开始时保留静止平衡需要的积分基准，实验临时增加的积分不能在停车后继续驱动车轮。
static uint8_t lineDriving;
static float lineBase;
static float velocityOutput(float speed)
{
    const LineInfo *run=Line_Read();
    uint8_t moving=(run->state==LINE_RUN || run->state==LINE_SETTLE);
    if(moving && !lineDriving)lineBase=pid_velocity.error_int_k_1;
    if(!moving && lineDriving){
        pid_velocity.error_int_k_1=lineBase;
        // 退出时不把上次非零的目标误差带入梯形积分。保留实测速度反馈用于刹车。
        pid_velocity.last_error=pid_velocity.setpoint-speed;
    }
    lineDriving=moving;
    float output=PID_Compute(&pid_velocity,speed);
    if(!moving)return output;

    // 积分的单位是米，可以理解为“车比指令少走了多少路”。起步被卡住时它会越攒越大，
    // 车一松开就猛追，实车指令 0.20 m/s 冲到过 0.28。圆弧模式超速时加快清掉多攒的部分。
    // 0.06 是给测速抖动留的余量；5 ms 调用一次。直线模式不受影响。
    float extra=speed-pid_velocity.setpoint-.06f;
    if(run->curve && extra>0 && pid_velocity.error_int_k_1>lineBase){
        pid_velocity.error_int_k_1-=2.0f*extra*.005f;
        if(pid_velocity.error_int_k_1<lineBase)pid_velocity.error_int_k_1=lineBase;
    }

    // 积分的单位是米，额外累计量暂限 ±0.30 m。只限制实验期间新增的部分。
    float sum=pid_velocity.error_int_k_1;
    if(sum>lineBase+.30f)pid_velocity.error_int_k_1=lineBase+.30f;
    if(sum<lineBase-.30f)pid_velocity.error_int_k_1=lineBase-.30f;
    // 前馈和持续速度误差共用原来 ±0.25 m/s² 的补偿范围，避免起步时两项叠加。
    // 命令进入匀速后，前馈逐渐为零，仍未跟上时由位移反馈接替。积分限制不放宽。
    float assist=run->accel+run->correction;
    if(assist>LINE_RAMP_M_S2)assist=LINE_RAMP_M_S2;
    if(assist< -LINE_RAMP_M_S2)assist=-LINE_RAMP_M_S2;
    // 速度环仍为 PI。用限幅后的积分重新计算输出，最后统一执行原有的加速度限幅。
    output=pid_velocity.Kp*pid_velocity.last_error+pid_velocity.Ki*pid_velocity.error_int_k_1+assist;
    if(output>pid_velocity.upper_limit)return pid_velocity.upper_limit;
    if(output<pid_velocity.lower_limit)return pid_velocity.lower_limit;
    return output;
}

static float omega_ref = 0.0f; // 轮胎转速目标值，单位rad/s
static float nudge;            // 当前实际多给的角度，单位度
// 每 5 ms 调用一次。逐渐加上去，0.3 秒内撤下来，避免角度目标突然跳变。
static float startNudge(void)
{
    float want=Line_Read()->nudge*START_NUDGE_MAX_DEG;
    float step=(want!=0 ? START_NUDGE_DEG_PER_S : START_NUDGE_MAX_DEG/.3f)*.005f;
    if(nudge<want){nudge+=step;if(nudge>want)nudge=want;}
    else if(nudge>want){nudge-=step;if(nudge<want)nudge=want;}
    return nudge*0.0174533f;
}
// 控制系统进程函数，用来进行pid运算
static float last_time = 0.0f; // 上一次计算时间
/* 5 ms task, 1 ms time base. Hold each signed error until the next sample.
 * Store millidegrees so an exact +/-15 degree mean never trips from sum drift. */
enum { GUARD_MS = 1000, GUARD_MDEG = 15000 };
static int32_t angle_history[GUARD_MS];
static int32_t angle_total, previous_mdeg;
static uint16_t angle_count, angle_head;
static uint32_t angle_tick, limit_tick;
static uint8_t have_angle, at_limit;

static void ResetWindow(void)
{
    have_angle = 0;
    angle_head = angle_count = 0;
    angle_total = 0;
}

static uint8_t CheckGuard(uint32_t now, float error_rad, float output, uint8_t valid)
{
    uint8_t cause = 0;
    if (output >= pid_velocity.upper_limit || output <= pid_velocity.lower_limit)
    {
        if (!at_limit) { limit_tick = now; at_limit = 1; }
        if ((uint32_t)(now - limit_tick) >= GUARD_MS) cause |= MOTOR_TRIP_LIMIT;
    }
    else at_limit = 0;

    if (!valid || error_rad != error_rad)
    {
        ResetWindow();
        return cause;
    }
    if (have_angle)
    {
        uint32_t elapsed = now - angle_tick;
        if (elapsed > GUARD_MS) elapsed = GUARD_MS;
        for (; elapsed; --elapsed)
        {
            if (angle_count == GUARD_MS) angle_total -= angle_history[angle_head];
            else ++angle_count;
            angle_history[angle_head] = previous_mdeg;
            angle_total += previous_mdeg;
            if (++angle_head == GUARD_MS) angle_head = 0;
        }
        if (angle_count == GUARD_MS &&
            (angle_total > GUARD_MDEG * GUARD_MS || angle_total < -GUARD_MDEG * GUARD_MS))
            cause |= MOTOR_TRIP_ANGLE;
    }
    float mdeg = error_rad * (1000.0f / 0.0174533f);
    /* Keep the 1000-term sum within int32_t even for corrupt inputs. */
    if (mdeg > 2000000.0f) mdeg = 2000000.0f;
    if (mdeg < -2000000.0f) mdeg = -2000000.0f;
    previous_mdeg = (int32_t)(mdeg + (mdeg < 0 ? -0.5f : 0.5f));
    angle_tick = now;
    have_angle = 1;
    return cause;
}

void App_Control_Proc(void)
{
    PERIODIC(5);                                        // 每5ms执行一次
    uint64_t current_time = GetUs();                    // 获取当前时间
    float dt = (current_time - last_time) * 1e-6;       // 计算时间间隔，单位秒
    // 原互补滤波角始终作为 A 路保留，单位为度。角速度环仍使用原来的 Gx。
    float original=App_MPU6050_GetPitch();
    float theta_dot = App_MPU6050_GetGx() * 0.0174533f; // 获取当前角速度反馈值，单位弧度/s

    // 改变速度环的设定值
    // PID_ChangeSP(&pid_velocity, 0.0f); 
    // 获取编码器测得的速度
    float control_l = App_Encoder_GetSpeed_L();
    float control_r = App_Encoder_GetSpeed_R();
    float omega = (control_l + control_r) / 2.0f;
    // 复用本轮左右轮速，避免重复调用测速函数改变它内部的低通滤波状态。
    // 编码器测的是相对车身的转速。按本车正方向减去俯仰角速度，再乘半径得到车轴速度。
    // 待机也更新全部算法，便于在开电机前记录静止数据。
    Pitch_Update(original,App_MPU6050_GetGx(),App_MPU6050_GetAx(),App_MPU6050_GetAy(),
                 App_MPU6050_GetAz(),App_MPU6050_GetAccelPitch(),
                 (omega-theta_dot)*(float)rw,App_MPU6050_SampleValid());
    Pose_Update(GetTick()); // 定位只读取计数和姿态，不改变控制目标。
    const PitchSnapshot *angles=Pitch_Read();
    // 只让选中的一路参与角度环、角度保护和倒立摆逆运算。下方 theta 统一用弧度。
    float selected=angles->deg[angles->active];
    float theta=selected*0.0174533f;
    // B、C、D 运行中遇到无效采样或角度越界，关闭驱动并复位控制器，不自动切回 A。
    if (angles->active && App_Motor_IsRequested() &&
        (!angles->ready || !(selected>=-180.0f && selected<=180.0f))) {
        App_Motor_Cmd(0);
        App_Control_Reset();
        return;
    }

    // 计算速度环的反馈值
    float omega2 = theta_dot * (lp + rw) / rw; // 将角速度转换为轮胎转速，单位rad/s
    float omega1 = omega - omega2; // 车身的运动速度，单位rad/s
    float x_dot = omega1 * rw; // 将轮胎转速转换为小车的速度，单位m/s
    float speed_out = 0.0f, theta_ref = 0.0f, theta_dot_ref = 0.0f;
    float theta_dot_dot_ref = 0.0f, x_dot_dot_ref = 0.0f, omega_diff = 0.0f;

    // 启动时姿态采样无效就取消本次启动，避免恢复后自行启动。
    if (App_Motor_IsRequested() && last_time == 0 && !App_MPU6050_SampleValid())
        App_Motor_Cmd(0);

    Line_Update(x_dot); // 先更新直线实验目标，再计算本周期速度环。
    // 待机只采集反馈和遥控目标，不积分、不累加轮速。
    if (App_Motor_IsRequested())
    {
        speed_out = velocityOutput(x_dot);
        theta_ref = balance_angle_rad + atan2f(speed_out, g) + startNudge();
        uint8_t trip = CheckGuard((uint32_t)pid_velocity.last_time,
                                  theta_ref - theta, speed_out, App_MPU6050_SampleValid());
        if (trip)
        {
            App_Motor_Trip(trip);
            App_Control_Reset();
            return;
        }
        PID_ChangeSP(&pid_theta, theta_ref);
        theta_dot_ref = PID_Compute(&pid_theta, theta);
        PID_ChangeSP(&pid_theta_dot, theta_dot_ref);
        theta_dot_dot_ref = PID_Compute(&pid_theta_dot, theta_dot);

        // 倒立摆的逆运算，首轮不积分待机时间。
        x_dot_dot_ref = (GRAVITY_GAIN * g * qsin(theta) - theta_dot_dot_ref * lp) / qcos(theta);
        if (last_time != 0)
            omega_ref += x_dot_dot_ref * dt / rw;

        // 转向环要用扣掉零偏后的读数。传感器静止时并不读 0（实车 -1.2 度/秒），
        // 不扣掉的话转向环会把这个偏差当成车在转，结果车真的以约 0.35 度/秒自己转。
        // 零偏测出来之前按 0 处理。
        float gz = (App_MPU6050_GetGz() - App_MPU6050_YawOffset()) * 0.0174533f;
        omega_diff = PID_Compute(&pid_turn, gz);
        App_Motor_SetSpeeds(omega_ref + omega_diff, omega_ref - omega_diff);
        last_time = current_time;
    }

    TelemetryFrame *t = App_Telemetry_Control((uint32_t)current_time);
    if (t) {
        t->speed_sp = pid_velocity.setpoint; t->speed = x_dot;
        t->speed_err = pid_velocity.last_error; t->speed_sum = pid_velocity.error_int_k_1;
        t->speed_out = speed_out;
        t->angle_sp = theta_ref; t->angle_err = pid_theta.last_error;
        t->angle_sum = pid_theta.error_int_k_1;
        t->rate_sp = theta_dot_ref; t->rate_err = pid_theta_dot.last_error;
        t->rate_sum = pid_theta_dot.error_int_k_1; t->rate_out = theta_dot_dot_ref;
        t->accel_sp = x_dot_dot_ref; t->wheel_sp = omega_ref;
        t->turn_sp = pid_turn.setpoint; t->turn_err = pid_turn.last_error;
        t->turn_sum = pid_turn.error_int_k_1; t->turn_out = omega_diff;
        t->control_l = control_l; t->control_r = control_r;
        if (speed_out >= pid_velocity.upper_limit || speed_out <= pid_velocity.lower_limit) t->flags |= 16;
        if (theta_dot_ref >= pid_theta.upper_limit || theta_dot_ref <= pid_theta.lower_limit) t->flags |= 32;
        if (theta_dot_dot_ref >= pid_theta_dot.upper_limit || theta_dot_dot_ref <= pid_theta_dot.lower_limit) t->flags |= 64;
        if (omega_diff >= pid_turn.upper_limit || omega_diff <= pid_turn.lower_limit) t->flags |= 128;
    }
}
// 对控制系统进行复位
void App_Control_Reset(void)
{
    lineDriving=0;
    Line_Stop(); // 按键关机、跌倒保护或复位后绝不续跑。
    ResetWindow();
    at_limit = 0;
    // 复位暂存的值
    omega_ref = 0.0f;
    nudge = 0.0f;
    last_time = 0.0f;

    // 复位pid控制器
    PID_Reset(&pid_velocity);
    PID_Reset(&pid_theta);
    PID_Reset(&pid_theta_dot);
    PID_Reset(&pid_turn);
    // PID_Reset 只清历史，不清目标。重新开启时不沿用上次遥控指令。
    PID_ChangeSP(&pid_velocity, 0.0f);
    PID_ChangeSP(&pid_theta, 0.0f);
    PID_ChangeSP(&pid_theta_dot, 0.0f);
    PID_ChangeSP(&pid_turn, 0.0f);
}

