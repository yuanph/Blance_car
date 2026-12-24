#include "app_line.h"
#include "app_path.h"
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
// 直行速度斜坡沿用每秒 0.25 m/s 的变化率。延迟为首轮试验估计值，不是硬件常数。
static const float ramp=LINE_RAMP_M_S2, brakeDelay=1.1f;
static uint32_t began,beat,previous,stable,progressTime;
static uint8_t epoch;
static float best,windowError;
static uint32_t windowStart;
static uint8_t watching;
// 圆弧模式：命令配置位 11 置 1。距离字段此时是半径（毫米），正数左转，负数右转。
#define ARC_FLAG 2048
// 实车转向速度约为指令的 30%（旧记录实测 0.30，按代码推算 0.29），圆弧模式按此放大指令。
#define TURN_SCALE 3.5f
#define TURN_CMD_MAX 4.6f // 放大后的转向指令上限（手动遥控最大为 15）
static uint8_t curve;
static float spunYaw; // 原地掉头时，最近一次确认“车头确实在转”的角度
// 起步推力：车走出这么远就撤掉；走不动的话，最晚过这么久也撤掉。
#define NUDGE_OFF_M .03f
#define NUDGE_MAX_MS 4000u
// 路线/圆弧模式原地掉头时车会边转边挪（实车约 15 厘米），转完能自己拐回路线，
// 所以只限制离起点多远。要小于 app_path.c 里的 LOST_M。
#define ALIGN_RADIUS_M .25f
// 直线到终点：进了 2 厘米之后，晃到 3 厘米以内仍算“在终点”，不重新计时。
#define SETTLE_KEEP_M .03f
static float nudgeX,nudgeY,nudgeUx,nudgeUy; // 开始“推一下”时的位置和朝向
static uint32_t nudgeSince;
static float length,reached; // 本次路线长度；停滞检查用的已走路程
// 手画路线：电脑先分包上传点，再用 L 命令启动。点直接存在 app_path 里。
static uint8_t uploaded;   // 已收到的点数
static uint16_t uploadSum; // 已收到点的校验值，回传给电脑核对
static float lastX,lastY;
const LineInfo *Line_Read(void){return &line;}
static int busy(void){return line.state>=LINE_WAIT && line.state<=LINE_SETTLE;}
static float clamp(float x,float m){return x>m?m:x< -m?-m:x;}
static void finish(uint8_t why){
    line.state=why;line.slow=watching=0;
    line.nudge=0;
    v=0;line.accel=line.correction=0;
    App_Control_SetMoveSpeed(0);
    App_Control_SetTurnSpeed(0);
}
void Line_Stop(void){if(busy())finish(LINE_CANCEL);}
// 速度环反馈含车身俯仰角速度，静止平衡也会出现瞬时尖峰。
// 启动看轮轴中心最近约 320 ms 的活动范围，同时检查最近 120 ms 是否正在离开原点。
typedef struct {float x,y,command;uint32_t ms;} SampleXY;
static SampleXY history[9];
static uint8_t count,head,historyEpoch;
void Line_Clear(void){Line_Stop();memset(&line,0,sizeof(line));count=head=0;uploaded=0;}
static void observe(const Pose *q,uint32_t now){
    if(!App_Motor_IsRequested() || !q->ready || q->gap || now-q->ms>120 ||
       !Pitch_Read()->ready || !App_MPU6050_SampleValid()){
        count=head=0;return;
    }
    if(count && (historyEpoch!=q->epoch || q->ms-history[head].ms>100))count=head=0;
    if(count && history[head].ms==q->ms)return;
    historyEpoch=q->epoch;
    head=(head+1)%9;
    // 此刻的 v 是上个定位区间内实际下发的速度目标，切勿先更新 v 再记录。
    history[head].command=v;
    history[head].x=q->x;history[head].y=q->y;history[head].ms=q->ms;
    if(count<9)count++;
}
// 9 个位置点包含 8 段路程。对比同一时间窗内的目标距离与实际纵向位移。
// 速度环原始反馈包含车身摆动。这里另用轮轴位移判断是否持续落后，
// 保留原 5 ms 反馈对快速扰动的响应。倒车时目标、位移和补偿均为负。
static float trackingCorrection(float next)
{
    if(count<9)return 0;
    const SampleXY *last=&history[head],*first=&history[(head+1)%9];
    float duration=(last->ms-first->ms)*.001f;
    float travel=(last->x-first->x)*ux+(last->y-first->y)*uy;
    float demand=0;
    for(unsigned k=0;k<8;k++){
        unsigned i=(head+9-k)%9;
        demand+=history[i].command*((history[i].ms-history[(i+8)%9].ms)*.001f);
    }
    float averageError=(demand-travel)/duration;
    float currentError=next-travel/duration;
    // 减速和换向时不要用旧误差继续推车。误差同向时取较小值，速度跟上即撤销。
    if(averageError*currentError<=0)return 0;
    return clamp(1.5f*clamp(averageError,fabsf(currentError)),ramp);
}

// 预留响应距离 |v|*T 和匀减速距离 v²/(2a)，反解当前允许的速度。
// 有理化后在剩余距离接近 0 时避免两个相近浮点数相减。
static float approachSpeed(float error)
{
    float d=fabsf(error),delaySpeed=ramp*brakeDelay;
    float limit=2*ramp*d/(sqrtf(delaySpeed*delaySpeed+2*ramp*d)+delaySpeed);
    return clamp(clamp(error*1.1f,limit),cruise);
}

static int stationary(const Pose *q);
// 速度斜坡、前馈和位移补偿。直线和圆弧共用，改完目标速度后下发。
static void drive(float target,float dt){
    // 用速度斜坡的斜率预估需要的加速度，正反向都有效。通过 120 ms 低通平滑起步和制动。
    // 只对指令做差分，不对带噪声的编码器速度求导。上下限沿用原来的 0.25 m/s²。
    float dv=clamp(target-v,ramp*dt);
    line.accel+=(dv/dt-line.accel)*dt/(.12f+dt);
    v+=dv;
    // 低通平滑补偿，制动时防止此前的起步补偿抵消减速指令。
    float wanted=trackingCorrection(v);
    if(wanted*dv<0)wanted=0;
    line.correction+=(wanted-line.correction)*dt/(.12f+dt);
    // 限制旧补偿的消退速率，避免速度目标稍有抖动就让俯仰指令跳变。
    // 制动时朝旧方向的残余补偿最多抵消本周期前馈，不允许把减速变为额外加速。
    if(line.correction*line.accel<0 && line.accel*dv>0)
        line.correction=clamp(line.correction,fabsf(line.accel));
    App_Control_SetMoveSpeed(v);
}

// 四分之一圆，起点在原点，起始方向为 heading。
static void buildArc(float radius){
    float side=radius>0?1.0f:-1.0f,r=fabsf(radius);
    int steps=(int)(r*1.5707963f/.08f)+1;
    Path_Clear();uploaded=0; // 圆弧会覆盖手画路线
    for(int i=0;i<=steps;i++){
        float a=1.5707963f*i/steps;
        float fx=r*sinf(a),fy=side*r*(1-cosf(a));
        Path_Add(fx*ux-fy*uy,fx*uy+fy*ux);
    }
    length=Path_Length();
    Path_Start(cruise);
}

// 最近约 0.3 秒轮轴沿车头方向的实际速度。用位置算，比编码器瞬时速度平稳。
static float axleSpeed(const Pose *q){
    if(count<9)return 0;
    const SampleXY *last=&history[head],*first=&history[(head+1)%9];
    float a=q->yaw*.01745329252f;
    return ((last->x-first->x)*cosf(a)+(last->y-first->y)*sinf(a))/((last->ms-first->ms)*.001f);
}
static void curveUpdate(const Pose *q,uint32_t now,float dt){
    PathCmd cmd=Path_Step(q->x,q->y,q->yaw,axleSpeed(q));
    if(cmd.state==PATH_LOST){finish(LINE_DEVIATION);return;}
    if(cmd.state==PATH_DONE){
        line.state=LINE_SETTLE;
        // 按位置判断是否停稳。瞬时速度在平衡时常有 0.1 m/s 的跳动。
        if(fabsf(v)>.005f || !stationary(q))stable=0;
        else if(!stable)stable=now;
        else if(now-stable>=600){finish(LINE_DONE);return;}
    }else{
        line.state=LINE_RUN;
        if(Path_Progress()>reached+.02f){reached=Path_Progress();progressTime=now;}
        // 原地掉头时路程不增加；只要车头确实在转，就不算停滞。
        if(cmd.spin){
            float turned=q->yaw-spunYaw;
            if(turned>180)turned-=360;
            if(turned< -180)turned+=360;
            if(fabsf(turned)>5){spunYaw=q->yaw;progressTime=now;}
        }
        line.slow=now-progressTime>3000;
        // 8 秒没有向前进展：卡住、打滑或原地打转，一律停止。
        if(now-progressTime>8000){finish(LINE_STALLED);return;}
    }
    // 位移补偿沿当前车头方向计算。
    ux=cosf(q->yaw*.01745329252f);uy=sinf(q->yaw*.01745329252f);
    drive(cmd.v,dt);
    App_Control_SetTurnSpeed(clamp(cmd.turn*TURN_SCALE,TURN_CMD_MAX));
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
static int hex(const char *s,int digits){
    int n=0;
    for(int i=0;i<digits;i++){
        int d=s[i];
        if(d>='0'&&d<='9')d-='0';
        else if(d>='A'&&d<='F')d=d-'A'+10;
        else return -1;
        n=n*16+d;
    }
    return n;
}
static int word(const char *s){return hex(s,4);}
static uint16_t crcByte(uint16_t crc,uint8_t b){
    crc^=(uint16_t)b<<8;
    for(int j=0;j<8;j++)crc=(uint16_t)((crc<<1)^((crc&32768)?0x1021:0));
    return crc;
}
static uint16_t crcText(const char *s,int n){
    uint16_t crc=65535;
    for(int i=0;i<n;i++)crc=crcByte(crc,(uint8_t)s[i]);
    return crc;
}
static uint16_t crc16(const char *s){return crcText(s,13);}
// 上传包：P + 首点序号(2) + 两个点 + CRC(4)，共 19 个字符。
// 每点为 x、y 各 3 位十六进制，单位厘米，12 位补码；800800 表示本包没有第二个点。
static void upload(const char *s){
    if(busy() || strlen(s)!=19)return;
    int index=hex(s+1,2);
    if(index<0 || hex(s+15,4)!=crcText(s,15))return;
    if(index==0){Path_Clear();uploaded=0;uploadSum=65535;}
    else if(index!=uploaded)return; // 重发的旧包或跳号的包都不处理
    for(int k=0;k<2;k++){
        int x=hex(s+3+6*k,3),y=hex(s+6+6*k,3);
        if(x<0 || y<0)return;
        if(x==0x800 && y==0x800)break;
        if(x>=0x800)x-=0x1000;
        if(y>=0x800)y-=0x1000;
        float fx=x*.01f,fy=y*.01f;
        // 第一个点必须是原点；相邻点最多相距 25 cm。
        if(!uploaded){if(x || y)return;}
        else if((fx-lastX)*(fx-lastX)+(fy-lastY)*(fy-lastY)>.0625f)return;
        if(!Path_Add(fx,fy))return;
        lastX=fx;lastY=fy;uploaded++;
        uploadSum=crcByte(uploadSum,(uint8_t)x);uploadSum=crcByte(uploadSum,(uint8_t)((uint16_t)x>>8));
        uploadSum=crcByte(uploadSum,(uint8_t)y);uploadSum=crcByte(uploadSum,(uint8_t)((uint16_t)y>>8));
    }
    // 借用回传帧里的目标字段报告进度：状态为待命，距离=点数，配置=校验值。
    line.state=LINE_IDLE;line.slow=line.curve=0;
    line.mm=uploaded;line.config=uploadSum&2047;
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
        if(tick>=0 && (uint16_t)(now-tick)<600 && now-beat<900){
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
    if(s[0]=='P'){upload(s);return;}
    if(busy() || s[0]!='L' || strlen(s)!=17 || word(s+13)!=crc16(s))return;
    int dist=word(s+1),cfg=word(s+5),tick=word(s+9);
    if(dist<0 || cfg<0 || tick<0)return;
    int mm=(int16_t)dist;
    // 低 9 位为航向加 180，接着两位为速度档，最高四位为原点编号。
    int deg=(cfg&511)-180;
    int arc=(cfg&ARC_FLAG)!=0;
    int most=arc?2000:8000,least=arc?400:200; // 圆弧半径限 0.4 到 2.0 m
    // 带圆弧标志且距离字段是 2 到 128 时，表示走手画路线，这个数是点数。
    int path=arc && mm>=2 && mm<=PATH_MAX;
    if(deg>180 || (!path && (mm< -most || mm>most || (mm>-least && mm<least))))return;
    // 保留 600 ms 指令时效、原点编号、5 cm 半径和运行时速度保护，逐项报告原因。
    if(!healthy(q,now)){line.state=LINE_REFUSED;return;}
    if((uint16_t)(now-tick)>=600){line.state=LINE_STALE;return;}
    if((cfg>>12)!=q->epoch || q->x*q->x+q->y*q->y>.0025f){line.state=LINE_ORIGIN;return;}
    if(!stationary(q)){line.state=LINE_MOVING;return;}
    if(path && mm!=uploaded){line.state=LINE_REFUSED;return;}
    line.mm=(int16_t)mm;line.config=cfg&2047;
    epoch=q->epoch;
    heading=(float)deg;
    ux=cosf(heading*.01745329252f);uy=sinf(heading*.01745329252f);
    cruise=.05f*(1+((cfg>>9)&3));
    began=beat=progressTime=now;previous=q->ms;stable=0;
    curve=(uint8_t)arc;line.curve=curve;
    length=fabsf(mm*.001f);
    if(path){
        length=Path_Length();Path_Start(cruise);
        // 起步方向和车头相差不超过 60 度：不原地对准，直接边走边拐上路线。
        float off=heading-q->yaw;
        if(off>180)off-=360;
        if(off< -180)off+=360;
        if(fabsf(off)<=60){heading=q->yaw;ux=cosf(heading*.01745329252f);uy=sinf(heading*.01745329252f);}
    }
    else if(curve)buildArc(mm*.001f);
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
    if(now-beat>=900){finish(LINE_LINK);return;}
    if(!healthy(q,now) || q->epoch!=epoch){finish(LINE_SENSOR);return;}
    // 每个掉头点多给 10 秒。
    uint32_t extra=curve?10000u*(uint32_t)Path_Corners():0u;
    if(now-began>20000u+extra+(uint32_t)(2000*length/cruise)){finish(LINE_TIMEOUT);return;}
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
    // 横向偏差检查只用于直线模式。
    if(!curve && fabsf(lateral)>.15f){finish(LINE_DEVIATION);return;}
    // 转向环输入为原车的差速目标，正值对应正 Gz。先对准再走，避免边转边走。
    App_Control_SetTurnSpeed(clamp(.105f*angle,1.5f));
    if(line.state==LINE_ALIGN){
        int drifted=curve ? q->x*q->x+q->y*q->y>ALIGN_RADIUS_M*ALIGN_RADIUS_M : fabsf(along)>.10f;
        if(now-began>15000 || drifted){finish(LINE_DEVIATION);return;}
        if(fabsf(angle)>3)stable=0;
        else if(!stable)stable=now;
        else if(now-stable>=300){
            line.state=LINE_RUN;stable=0;progressTime=now;reached=0;
            line.nudge=(!curve && line.mm<0)?-1:1;
            nudgeX=q->x;nudgeY=q->y;nudgeSince=now;
            nudgeUx=cosf(q->yaw*.01745329252f);nudgeUy=sinf(q->yaw*.01745329252f);
        }
        return;
    }
    // 车已经朝起步方向走了 3 厘米，或超过 4 秒，就撤掉起步推力。
    if(line.nudge && (((q->x-nudgeX)*nudgeUx+(q->y-nudgeY)*nudgeUy)*line.nudge>=NUDGE_OFF_M
                      || now-nudgeSince>=NUDGE_MAX_MS))
        line.nudge=0;
    if(curve){curveUpdate(q,now,dt);return;}
    if(fabsf(angle)>20 || (line.mm>0? -error:error)>.12f){finish(LINE_DEVIATION);return;}
    // 15 mm 只决定提示，不再把慢速前进当成堵转。
    // 在原限速下稳定给速才检查停滞。比较两个窗口的平均位置，降低单帧平衡摆动的影响。
    if(fabsf(error)<best-.015f){best=fabsf(error);progressTime=now;}
    line.slow=(now-progressTime>3000 && fabsf(error)>.04f);
    float target=approachSpeed(error);
    if(fabsf(v)<cruise || fabsf(target)<cruise || count<9){
        watching=0;
    }else{
        float mean=0;
        for(unsigned i=0;i<9;i++)mean+=history[i].x*ux+history[i].y*uy;
        float distance=fabsf(line.mm*.001f-mean/9.0f);
        if(!watching){
            watching=1;windowStart=now;windowError=distance;
        }else if(now-windowStart>3000){
            // 已持续给出巡航速度且到目标的平均距离没有缩短，撤销驱动目标，防止顶着障碍物持续推。
            if(distance>=windowError){finish(LINE_STALLED);return;}
            windowStart=now;windowError=distance;
        }
    }
    // 比例减速，限制加减速斜率。终点附近允许低速回调，避免过冲后一直倒退。
    // 只改变开始减速的位置，停车验收条件沿用原值。
    if(fabsf(error)<=.02f || (line.state==LINE_SETTLE && fabsf(error)<=SETTLE_KEEP_M)){
        // 进入 2 cm 验收区后继续细调到 5 mm 内，避免总在边界提前刹停。
        if(fabsf(error)<=.005f)target=0;
        line.state=LINE_SETTLE;
        // 平衡车到位后仍会轻微来回晃，瞬时车速和速度指令很难同时归零，
        // 所以按位置判断：离目标 2 cm 以内、朝向对、位置基本不动，保持 0.6 秒就算完成。
        if(fabsf(angle)>3 || !stationary(q))stable=0;
        else if(!stable)stable=now;
        else if(now-stable>=600){finish(LINE_DONE);return;}
    }else{stable=0;line.state=LINE_RUN;}
    drive(target,dt);
}
