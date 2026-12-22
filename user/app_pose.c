#include "app_pose.h"
#include "app_encoder.h"
#include "app_mpu6050.h"
#include "app_pitch.h"
#include "qmath.h"

static Pose pos;
static uint16_t left0, right0;
static uint32_t sum0;
static uint8_t errors, zero, cycles;
static float pitch0;
// 二状态卡尔曼：航向角和 Gz 零偏。p、c、b 为协方差，ref 为轮式航向参考。
static float bias, p = .01f, c, b = 4.0f, ref;
static const float rad = .01745329252f;
const Pose *Pose_Read(void) { return &pos; }
void Pose_Zero(void) { zero = 1; }
static float wrap(float a)
{
    while (a >= 180)
        a -= 360;
    while (a < -180)
        a += 360;
    return a;
}

// 按原电脑航向实验的 40 ms 窗口融合。dw、dg 是同一窗口的转角，单位度。
static void integrate(int dl, int dr, float dg, float dt, float dp)
{
    const float countDeg = 360.0f * 1500.0f / (22.0f * 30613.0f);
    float dw = (dl - dr) * countDeg * (.032f / .160f);
    float step = dg - bias * dt;
    float pred = pos.yaw + step;
    float pp = p - 2 * dt * c + dt * dt * b + .0025f * dt;
    float cc = c - dt * b, bb = b + .0004f * dt;
    float sigma = (!dl && !dr) ? .045f : .18f + .035f * fabsf(dw);
    float r = sigma * sigma, s = pp + r;
    float err = wrap(ref + dw - pred);
    // 把“本帧轮差异常”和“历史航向已经漂移”分开处理。
    // 只有本帧增量冲突时才放弃轮差。若裸 Gz 与轮差一致、扣零偏后
    // 反而冲突，说明旧零偏值得怀疑，不能让它一直否决轮速观测。
    float gate = .65f + .12f * fabsf(step) + 4 * dt * sqrtf(b);
    uint8_t slow = fabsf(dw) <= 8 * dt;
    uint8_t conflict = fabsf(dw - step) > gate;
    uint8_t stale = slow && conflict && fabsf(dg - dw) <= .65f;
    // 轮子没动，但陀螺仪相对开机零偏明显在转：只信陀螺仪
    uint8_t turned = !dl && !dr &&
                     fabsf(dg - App_MPU6050_YawOffset() * dt) > 1.0f * dt;
    pos.rejected = (conflict && !stale) || turned;
    if (pos.rejected)
    {
        ref = wrap(pred);
        p = pp;
        c = cc;
        b = bb;
    }
    else
    {
        // 本帧增量可信但累计误差过大时，保留轮式参考，重新估计零偏。
        // 恢复初始协方差，让已收敛的滤波器重新响应。不能直接把
        // ref 改成预测值，否则每次拒绝都会永久记下一截漂移。
        if (slow && (stale || (fabsf(err) > .65f && err * err > 16 * s)))
        {
            bb = 4.0f;
            cc = -dt * bb;
            pp = .01f + dt * dt * bb + .0025f * dt;
            s = pp + r;
        }
        float kb = slow ? cc / s : 0;
        ref = wrap(ref + dw);
        step += pp / s * err;
        bias += kb * err;
        p = pp * r / s;
        c = cc * r / s;
        b = bb - 2 * kb * cc + kb * kb * s;
    }
    // 编码器相对车身转动，按原车轴速度公式减去俯仰变化。倒车时 ds 为负。
    // 用区间中点航向投影，并按圆弧弦长修正，避免跨正负 180 度时方向翻转。
    float ds = .032f * rad * ((dl + dr) * .5f * countDeg - dp);
    float half = .5f * step * rad, mid = pos.yaw * rad + half;
    if (fabsf(half) > .001f)
        ds *= sinf(half) / half;
    pos.x += ds * cosf(mid);
    pos.y += ds * sinf(mid);
    pos.yaw = wrap(pos.yaw + step);
}

void Pose_Update(uint32_t ms)
{
    uint32_t elapsed = ms - pos.ms;
    uint8_t flags = App_MPU6050_YawFlags();
    // 按 8 个控制周期取一次样，避免毫秒时钟抖动把 39 ms 的窗口拖至 44 ms。
    if (pos.ready && !zero && ++cycles < 8)
        return;
    cycles = 0;
    if (!(flags & 4) || !App_MPU6050_SampleValid() || !Pitch_Read()->ready)
    {
        if (pos.ready)
            pos.gap = 1;
        return;
    }
    uint16_t l = App_Encoder_CountL(), r = App_Encoder_CountR();
    uint32_t z = App_MPU6050_YawSum();
    float pitch = Pitch_Read()->deg[2];
    if (!pos.ready || zero)
    {
        // 重置坐标时同时建立新计数基线，保留已学到的陀螺零偏。
        pos.x = pos.y = pos.yaw = ref = c = 0;
        p = .01f;
        // 原点只定义坐标，保留零偏估计值，但允许新观测快速纠正旧值。
        b = 4.0f;
        pos.gap = pos.rejected = zero = 0;
        pos.ready = 1;
        pos.epoch = (pos.epoch + 1) & 15;
    }
    else if (!elapsed || elapsed > 240 || errors != (flags >> 3))
    {
        // 缺样期间位移未知，冻结这一段，整次实验标为不完整，直到重新设原点。
        pos.gap = 1;
    }
    else
    {
        // 先做无符号差再转有符号，允许累计值回绕。原码每个采样周期为 5 ms。
        integrate((int16_t)(l - left0), (int16_t)(r - right0),
                  (int32_t)(z - sum0) * (2000.0f / 32768 * .005f), elapsed * .001f, wrap(pitch - pitch0));
    }
    left0 = l;
    right0 = r;
    sum0 = z;
    pitch0 = pitch;
    errors = flags >> 3;
    pos.ms = ms;
}
