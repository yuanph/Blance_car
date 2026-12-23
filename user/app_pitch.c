#include "app_pitch.h"
#include "app_motor.h"
#include "qmath.h"

// 入口在 app_control.c 的 App_Control_Proc，每个控制周期（标称 5 ms）算一次。
// A 直接使用原互补滤波的角度。B、C、D 分别使用 kf[0]、kf[1]、kf[2]，互不覆盖状态。
// 调试时看 out.deg[0..3]、out.active 和各路 kf[i].bias、gain、variance。
// angle 为俯仰角（度）。Gx 已扣除原有的 -4.35 度/秒，bias 只估计剩余零偏。
// p、cross、b 对应协方差矩阵 P 的左上、非对角、右下元素，b 不是零偏本身。
typedef struct {
    float angle, bias, p, cross, b, gain, variance;
} Estimate;
static PitchSnapshot out={{0},2,0,0,0}; // 上电选 C，自适应卡尔曼。仍需预热完成才能启动。
static Estimate kf[3];
static unsigned count; // 有效样本累计到 200 后停止计数，避免长时间运行后回绕。
static float lastSpeed, accel, normRef;
static uint8_t haveSpeed;
static unsigned quiet;      // 电机关着且车身静止已持续多少个周期
static float goodBias[3];   // 长时间静止时记下的零偏，拿起放下后用它恢复
static float bound(float v,float m) {return v>m?m:v< -m?-m:v;}
const PitchSnapshot *Pitch_Read(void) {return &out;}
uint8_t Pitch_Select(uint8_t index)
{
    // 驱动已请求启动时（含等待首次控制）禁止换路，避免角度突变引发电机冲击。
    if(index>3 || App_Motor_IsRequested()) return 0;
    if(index && !out.ready) return 0;
    out.active=index;
    return 1;
}

static void correct(Estimate *f,float rate,float observation,float variance)
{
    const float dt=.005f;
    // 预测：先从角速度减去估计零偏，再乘以时间得到本周期的角度增量。
    // 状态转移 F = [[1,-dt],[0,1]]，观测 H = [1,0]，只测角度。
    // 下方 p、c、b 是预测后的协方差。过程噪声每秒分别增加 0.02 和 0.0004。
    float pred=f->angle+(rate-f->bias)*dt;
    float p=f->p+dt*(dt*f->b-2.0f*f->cross)+.02f*dt;
    float c=f->cross-dt*f->b;
    float b=f->b+.0004f*dt;
    // variance 是本次加速度倾角的观测方差 R。R 越大，加速度计对角度的修正越小。
    // 两个增益分别是 p/(p+R) 和 c/(p+R)，这里只做一次除法。
    float inv=1.0f/(p+variance);
    float err=observation-pred;
    // 跨过正负 180 度时取短方向，例如 179 度到 -179 度只相差 2 度。
    if(err>180.0f) err-=360.0f;
    if(err< -180.0f) err+=360.0f;
    f->gain=p*inv;
    f->variance=variance;
    f->angle=pred+f->gain*err;
    if(f->angle>180.0f) f->angle-=360.0f;
    if(f->angle< -180.0f) f->angle+=360.0f;
    // 用同一角度误差修正剩余零偏，限制在正负 5 度/秒内，再更新协方差。
    f->bias=bound(f->bias+c*inv*err,5.0f);
    f->p=variance*f->gain;
    f->cross=variance*c*inv;
    f->b=b-c*c*inv;
}

void Pitch_Update(float original,float gx,float ax,float ay,float az,
                  float accelAngle,float axleSpeed,uint8_t valid)
{
    out.deg[0]=original;
    out.adaptive=out.compensated=0;
    // 读数无效时，三路卡尔曼保持上次结果。恢复时不跨越缺样区间求轮速差分。
    if(!valid) {haveSpeed=0;out.ready=0;return;}
    float norm2=ax*ax+ay*ay+az*az;
    // 用第一次有效加速度倾角初始化 B、C、D，原始 A 路仍按老程序启动。
    if(count==0){
        normRef=(norm2>.64f && norm2<1.56f)?norm2:1.0f;
        for(unsigned i=0;i<3;i++){
            kf[i].angle=accelAngle;
            kf[i].p=.25f;
            kf[i].b=.25f;
        }
    }
    // 车轴速度单位为米/秒。差分乘 200 得到米/秒²，随后做 40 ms 一阶低通。
    // 离散系数 dt/(时间常数+dt) = 5/(40+5) = 1/9，用来抑制轮速量化噪声。
    if(haveSpeed) accel+=((axleSpeed-lastSpeed)*200.0f-accel)*(1.0f/9.0f);
    else accel=0;
    lastSpeed=axleSpeed; haveSpeed=1;
    // 三轴读数单位为 g。待机且运动较小时，缓慢学习模长平方的参考值。
    // 用模长平方比较，既避免开方，也不强制要求这块传感器静止时恰好读到 1 g。
    if(!App_Motor_IsRequested() && fabsf(gx)<3 && fabsf(axleSpeed)<.01f &&
       norm2>.64f && norm2<1.56f) normRef+=.01f*(norm2-normRef);
    // C、D 共用 R。模长变化明显或加速度倾角偏离 C 路预测时增大 R。
    // 这里的 residual 用于判断可信度，实际滤波更新仍在 correct 里扣除各路零偏。
    float vibration=bound((norm2-normRef)*6.0f,10.0f);
    float residual=bound((accelAngle-(kf[1].angle+gx*.005f))*.35f,10.0f);
    float r=1.0f+vibration*vibration+residual*residual;
    out.adaptive=(r>2.0f); // 仅标记明显降权。即使标志为 0，R 也可能略大于 1。
    // D 路近直立近似：Ay 包含重力投影和车轴平动加速度。candidate 换算成 g。
    // 用 Az 乘预测角（弧度）近似重力在 Y 轴的投影，err 是剩余的加速度。
    // 这里没有补偿传感器绕轮轴旋转产生的加速度，模型参数仍需实车验证。
    float obsD=accelAngle;
    float candidate=accel*(1.0f/9.81f);
    float err=ay-az*(kf[2].angle+gx*.005f)*.017453293f;
    // 初始化后，车身接近直立、转动和振动有限，且两种加速度方向与幅值相符才补偿。
    // 只扣估计量的一半，且不超过残差。条件不满足时 D 使用原始倾角，保留自己的历史状态。
    if(count>=40 && fabsf(accelAngle)<25 && fabsf(gx)<80 && az>.65f &&
       fabsf(accel)>.12f && fabsf(accel)<3.0f && fabsf(vibration)<2.0f &&
       candidate*err>0 && fabsf(candidate-err)<.10f){
        float delta=bound(.5f*candidate,fabsf(err));
        obsD=qatan2(ay-delta,az)*57.2957795f;
        out.compensated=1;
    }
    // 电机关着时车轮不出力，车身不动时加速度计读到的就是重力方向。
    // 拿起、转动车身后估计值可能偏几十度（实车记录到 38 度），靠滤波拉回要好几秒，
    // 这期间开电机车会猛冲。所以静止 0.3 秒后，偏差超过 2 度就直接对齐加速度计。
    if(!App_Motor_IsRequested() && fabsf(gx)<5 && fabsf(axleSpeed)<.02f && fabsf(norm2-normRef)<.16f){
        if(quiet<600) ++quiet;
    } else quiet=0;
    if(quiet>=60){
        float diff=accelAngle-kf[1].angle;
        if(diff>180.0f) diff-=360.0f;
        if(diff< -180.0f) diff+=360.0f;
        for(unsigned i=0;i<3;i++){
            if(fabsf(diff)>2.0f){
                kf[i].angle=accelAngle;
                kf[i].bias=goodBias[i];
                kf[i].p=.25f; kf[i].cross=0; kf[i].b=.25f;
            } else if(quiet>=600 && fabsf(diff)<1.0f) goodBias[i]=kf[i].bias;
        }
    }
    // B 固定 R=1 度²；C 自适应 R；D 在自适应 R 的基础上使用补偿后的观测角。
    correct(&kf[0],gx,accelAngle,1.0f);
    correct(&kf[1],gx,accelAngle,r);
    correct(&kf[2],gx,obsD,r);
    for(unsigned i=0;i<3;i++) out.deg[i+1]=kf[i].angle;
    if(count<200) ++count;
    out.ready=(count>=200);
}
