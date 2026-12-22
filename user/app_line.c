#include "app_line.h"
#include "app_pose.h"
#include "app_motor.h"
#include "app_control.h"
#include "app_pitch.h"
#include "app_mpu6050.h"
#include "delay.h"
#include <math.h>
#include <string.h>

// 只改原有速度环和转向环的目标。控制参数为首轮试验初值，需用实车记录校准。
static LineInfo line;
static float ux,uy,heading,cruise,v,measured;
static uint32_t began,beat,previous,stable,progressTime;
static uint8_t epoch;
static float best;
const LineInfo *Line_Read(void){return &line;}
static int busy(void){return line.state>=LINE_WAIT && line.state<=LINE_SETTLE;}
static float clamp(float x,float m){return x>m?m:x< -m?-m:x;}
static void finish(uint8_t why){
    line.state=why;
    v=0;line.accel=0;
    App_Control_SetMoveSpeed(0);
    App_Control_SetTurnSpeed(0);
}
void Line_Stop(void){if(busy())finish(LINE_CANCEL);}
// 速度环反馈含车身俯仰角速度，静止平衡也会出现瞬时尖峰。
// 启动看轮轴中心最近约 320 ms 的活动范围，同时检查最近 120 ms 是否正在离开原点。
typedef struct {float x,y;uint32_t ms;} SampleXY;
static SampleXY history[9];
static uint8_t count,head,historyEpoch;
void Line_Clear(void){Line_Stop();memset(&line,0,sizeof(line));count=head=0;}
static void observe(const Pose *q,uint32_t now){
    if(!App_Motor_IsRequested() || !q->ready || q->gap || now-q->ms>120 ||
       !Pitch_Read()->ready || !App_MPU6050_SampleValid()){
        count=head=0;return;
    }
    if(count && (historyEpoch!=q->epoch || q->ms-history[head].ms>100))count=head=0;
    if(count && history[head].ms==q->ms)return;
    historyEpoch=q->epoch;
    head=(head+1)%9;
    history[head].x=q->x;history[head].y=q->y;history[head].ms=q->ms;
    if(count<9)count++;
}
static int stationary(const Pose *q){
    if(count<9 || historyEpoch!=q->epoch || history[head].ms!=q->ms)return 0;
    float xmin=q->x,xmax=q->x,ymin=q->y,ymax=q->y;
    for(unsigned i=0;i<9;i++){
        float x=history[i].x,y=history[i].y;
        if(x<xmin)xmin=x;
        if(x>xmax)xmax=x;
        if(y<ymin)ymin=y;
        if(y>ymax)ymax=y;
    }
    float dx=xmax-xmin,dy=ymax-ymin;
    if(dx*dx+dy*dy>.025f*.025f)return 0;
    const SampleXY *recent=&history[(head+6)%9];
    float limit=(q->ms-recent->ms)*.0001f; // 0.10 m/s × 实际经过的毫秒数
    dx=q->x-recent->x;dy=q->y-recent->y;
    return dx*dx+dy*dy<limit*limit;
}


// 只接受固定长度大写十六进制指令，防止半包或参数溢出启动实验。
static int word(const char *s){
    int n=0;
    for(int i=0;i<4;i++){
        int d=s[i];
        if(d>='0'&&d<='9')d-='0';
        else if(d>='A'&&d<='F')d=d-'A'+10;
        else return -1;
        n=n*16+d;
    }
    return n;
}
static uint16_t crc16(const char *s){
    uint16_t crc=65535;
    for(int i=0;i<13;i++){
        crc^=(uint16_t)s[i]<<8;
        for(int j=0;j<8;j++)crc=(uint16_t)((crc<<1)^((crc&32768)?0x1021:0));
    }
    return crc;
}
static int healthy(const Pose *q,uint32_t now){
    return App_Motor_IsRequested() && Pitch_Read()->ready && App_MPU6050_SampleValid()
        && q->ready && !q->gap && now-q->ms<=120 && fabsf(q->yaw)<=180
        && fabsf(q->x)<30 && fabsf(q->y)<30 && fabsf(measured)<.6f;
}
void Line_Command(const char *s){
    const Pose *q=Pose_Read();
    uint32_t now=GetTick();
    // K 回送最近位置帧的车端毫秒时间低位。旧数据不能无限续期。
    if(s[0]=='K' && strlen(s)==5 && busy()){
        int tick=word(s+1);
        if(tick>=0 && (uint16_t)(now-tick)<300 && now-beat<450){
            beat=now;
            if(line.state==LINE_WAIT){
                // 首次有效心跳结束蓝牙握手。等待确认时车辆没有执行轨迹控制，
                // 以当前定位帧重新计时，下一帧开始对准，不能把通信耗时当成丢采样。
                // 只在状态切换时更新基准，后续心跳不改变控制周期或掩盖真实漏采。
                previous=q->ms;
                line.state=LINE_ALIGN;
            }
        }
        return;
    }
    if(busy() || s[0]!='L' || strlen(s)!=17 || word(s+13)!=crc16(s))return;
    int dist=word(s+1),cfg=word(s+5),tick=word(s+9);
    if(dist<0 || cfg<0 || tick<0)return;
    int mm=(int16_t)dist;
    // 低 9 位为航向加 180，接着两位为速度档，最高四位为原点编号。
    int deg=(cfg&511)-180;
    if(deg>180 || (cfg&2048) || mm< -8000 || mm>8000 || (mm>-200 && mm<200))return;
    // 保留 300 ms 指令时效、原点编号、5 cm 半径和运行时速度保护，逐项报告原因。
    if(!healthy(q,now)){line.state=LINE_REFUSED;return;}
    if((uint16_t)(now-tick)>=300){line.state=LINE_STALE;return;}
    if((cfg>>12)!=q->epoch || q->x*q->x+q->y*q->y>.0025f){line.state=LINE_ORIGIN;return;}
    if(!stationary(q)){line.state=LINE_MOVING;return;}
    line.mm=(int16_t)mm;line.config=cfg&2047;
    epoch=q->epoch;
    heading=(float)deg;
    ux=cosf(heading*.01745329252f);uy=sinf(heading*.01745329252f);
    cruise=.05f*(1+((cfg>>9)&3));
    began=beat=progressTime=now;previous=q->ms;stable=0;
    best=fabsf(mm*.001f);
    // 收到开始命令先归零，只有电脑收到参数回显并返回心跳才允许运动。
    finish(LINE_WAIT);
}
void Line_Update(float velocity){
    const Pose *q=Pose_Read();
    uint32_t now=GetTick();
    measured=velocity;
    observe(q,now);
    if(!busy())return;
    // 每 5 ms 检查失联、姿态、坐标系和超时。退出时保持原平衡环工作。
    if(now-beat>=450){finish(LINE_LINK);return;}
    if(!healthy(q,now) || q->epoch!=epoch){finish(LINE_SENSOR);return;}
    if(now-began>20000u+(uint32_t)(2000*fabsf(line.mm*.001f)/cruise)){finish(LINE_TIMEOUT);return;}
    if(q->ms==previous || line.state==LINE_WAIT)return;
    // 真正的定位更新中断归为传感器异常（状态 8），与路线偏差（状态 9）区分。
    uint32_t elapsed=q->ms-previous;
    if(elapsed>160u){finish(LINE_SENSOR);return;}
    float dt=elapsed*.001f;
    previous=q->ms;
    // 位置投影到目标方向。倒车只改变距离符号，车头仍保持指定航向。
    float along=q->x*ux+q->y*uy;
    float lateral=q->y*ux-q->x*uy;
    float error=line.mm*.001f-along;
    float angle=heading-q->yaw;
    if(angle>180)angle-=360;
    if(angle< -180)angle+=360;
    if(fabsf(lateral)>.15f){finish(LINE_DEVIATION);return;}
    // 转向环输入为原车的差速目标，正值对应正 Gz。先对准再走，避免边转边走。
    App_Control_SetTurnSpeed(clamp(.105f*angle,1.5f));
    if(line.state==LINE_ALIGN){
        if(now-began>15000 || fabsf(along)>.10f){finish(LINE_DEVIATION);return;}
        if(fabsf(angle)>3)stable=0;
        else if(!stable)stable=now;
        else if(now-stable>=300){line.state=LINE_RUN;stable=0;progressTime=now;}
        return;
    }
    if(fabsf(angle)>20 || (line.mm>0? -error:error)>.12f){finish(LINE_DEVIATION);return;}
    // 连续 3 秒没有接近终点时停止，防止卡住后持续给速度。
    if(fabsf(error)<best-.015f){best=fabsf(error);progressTime=now;}
    if(now-progressTime>3000 && fabsf(error)>.04f){finish(LINE_STALLED);return;}
    // 比例减速，限制加减速斜率。终点附近允许低速回调，避免过冲后一直倒退。
    float target=clamp(error*1.1f,cruise);
    if(fabsf(error)<=.02f){
        // 进入 2 cm 验收区后继续细调到 5 mm 内，避免总在边界提前刹停。
        if(fabsf(error)<=.005f)target=0;
        line.state=LINE_SETTLE;
        if(fabsf(velocity)>.05f || fabsf(angle)>3 || fabsf(v)>.005f)stable=0;
        else if(!stable)stable=now;
        else if(now-stable>=600){finish(LINE_DONE);return;}
    }else{stable=0;line.state=LINE_RUN;}
    // 用速度斜坡的斜率预估需要的加速度，正反向都有效。通过 120 ms 低通平滑起步和制动。
    // 只对指令做差分，不对带噪声的编码器速度求导。上下限沿用原来的 0.25 m/s²。
    float dv=clamp(target-v,.25f*dt);
    line.accel+=(dv/dt-line.accel)*dt/(.12f+dt);
    v+=dv;
    App_Control_SetMoveSpeed(v);
}
