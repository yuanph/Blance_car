#include <assert.h>
#include <stdio.h>
#include "app_line.c"
#include "app_path.c"
static Pose q;
static PitchSnapshot pitch={{0},2,1,0,0};
static int motor=1;
static uint32_t t;
static float move,turn;
uint32_t GetTick(void){return t;}
const Pose *Pose_Read(void){return &q;}
const PitchSnapshot *Pitch_Read(void){return &pitch;}
uint8_t App_MPU6050_SampleValid(void){return 1;}
uint8_t App_Motor_IsRequested(void){return motor;}
void App_Control_SetMoveSpeed(float x){move=x;}
void App_Control_SetTurnSpeed(float x){turn=x;}
static void init(void){
    Line_Clear();t=100;q=(Pose){0,0,0,t,1,0,0,1};measured=0;
    for(int i=8;i>=0;i--){q.ms=t=100u-40u*i;Line_Update(0);}
}
static void begin(int mm,int deg){
    char cmd[24];
    init();
    sprintf(cmd,"L%04X%04X0064",(unsigned)(uint16_t)mm,0x1200+deg+180);
    sprintf(cmd+13,"%04X",crc16(cmd));
    Line_Command(cmd);assert(line.state==LINE_WAIT && move==0 && turn==0);
    Line_Command("K0064");assert(line.state==LINE_ALIGN);
}
static void step(int freeMove){
    char msg[8];t+=40;q.ms=t;
    sprintf(msg,"K%04X",t&65535);Line_Command(msg);
    // 理想速度跟随模型只检查指令符号、投影和收敛逻辑，不模拟实车动力学。
    if(freeMove){
        q.yaw+=turn*.04f*20;
        q.x+=move*.04f*cosf(q.yaw*.017453293f);
        q.y+=move*.04f*sinf(q.yaw*.017453293f);
    }
    float old=move;
    Line_Update(move);
    assert(fabsf(line.accel)<=.25001f);
    assert(fabsf(move)<=.10001f && fabsf(turn)<=1.5f);
    if(busy())assert(fabsf(old-move)<.0101f);
}
// 上一版测试在发 L 的同一时刻就确认，漏掉了蓝牙往返延迟。
static void delayed(int wait){
    init();
    char cmd[24];
    sprintf(cmd,"L064016B40064");
    sprintf(cmd+13,"%04X",crc16(cmd));
    Line_Command(cmd);
    for(int ms=40;ms<=wait;ms+=40){
        t+=40;q.ms=t;q.yaw=.28f;q.x=.008f;
        Line_Update(0);
        assert(line.state==LINE_WAIT && move==0 && turn==0);
    }
    sprintf(cmd,"K%04X",(t-120)&65535);
    Line_Command(cmd);
    Line_Update(0);
    printf("wait=%d ms after_ack=%d ",wait,line.state);
    for(int j=0;j<12 && busy();j++)step(0);
    printf("state=%d speed=%.4f\n",line.state,move);
    fflush(stdout);
}
int main(void){
    // 记录的两段车端坐标，包含蓝牙隔帧的 80 ms 间隔。瞬时速度尖峰为人为注入。
    int times[2][9]={{22460,22500,22580,22620,22660,22700,22780,22820,22860},
                     {32955,32995,33035,33075,33155,33195,33235,33275,33355}};
    int xs[2][9]={{1,2,3,3,2,1,-3,-5,-7},{-6,-4,-2,-2,0,0,-2,-3,-6}};
    for(int k=0;k<2;k++){
        init();Line_Clear();
        for(int i=0;i<9;i++){
            q.ms=t=times[k][i];q.x=xs[k][i]*.001f;Line_Update(i==8?.14f:0);
        }
        char cmd[24];sprintf(cmd,"L064016B4%04X",t-160);sprintf(cmd+13,"%04X",crc16(cmd));
        Line_Command(cmd);assert(line.state==LINE_WAIT && !move);
        printf("logged window end=%u injected=0.14 state=%u\n",t,line.state);
    }
    init();t=700;q.ms=t;Line_Command("L096012B40064E60C");assert(line.state==LINE_STALE);
    init();q.x=.051f;Line_Command("L096012B40064E60C");assert(line.state==LINE_ORIGIN);
    init();Line_Clear();Line_Update(0);Line_Command("L096012B40064E60C");assert(line.state==LINE_MOVING);
    init();for(int j=0;j<9;j++){q.x=.005f*j;t=q.ms=100u-40u*(8-j);Line_Update(.125f);}
    Line_Command("L096012B40064E60C");assert(line.state==LINE_MOVING);
    init();Line_Update(.61f);Line_Command("L096012B40064E60C");assert(line.state==LINE_REFUSED);
    puts("PASS stale, origin, warmup, rolling, overspeed");
    for(int w=200;w<=280;w+=40){
        delayed(w);
        assert(line.state==LINE_RUN && move>0);
    }
    begin(1600,0);t+=200;q.ms=t;Line_Update(0);
    assert(line.state==LINE_SENSOR && !move && !turn);
    puts("PASS real 200 ms sampling gap stops with state=8");
    delayed(400);
    assert(line.state==LINE_RUN && move>0);

    init();Line_Command("L096012B40064E60B");assert(line.state==0);
    motor=0;Line_Command("L096012B40064E60C");assert(line.state==LINE_REFUSED);
    motor=1;Line_Command("L096012B40064E60C");assert(line.state==LINE_WAIT);
    t+=900;Line_Update(0);assert(line.state==LINE_LINK && !move && !turn);
    begin(1600,0);
    while(line.state==LINE_ALIGN && t<1000)step(0);
    step(0);
    assert(fabsf(line.accel-.0625f)<1e-6f);
    Line_Stop();assert(line.accel==0 && move==0);
    for(int i=0;i<3;i++){
        begin(i==1?-2400:2400,i==2?90:0);
        for(int j=0;j<1200 && busy();j++)step(1);
        printf("ideal model: state=%d x=%.6f y=%.6f yaw=%.6f\n",line.state,q.x,q.y,q.yaw);
        assert(line.state==LINE_DONE && move==0 && turn==0);
        assert(fabsf(q.x-(i==2?0:i==1?-2.4f:2.4f))<.021f && fabsf(q.y-(i==2?2.4f:0))<.021f);
    }
    // 每 40 ms 走 0.12 mm，3 秒推进 9 mm。正反两个方向均应提示并继续。
    for(int sign=-1;sign<=1;sign+=2){
        begin(sign*2400,0);
        for(int i=0;i<110;i++){q.x+=sign*.00012f;step(0);}
        assert(line.state==LINE_RUN && line.slow && move*sign>0);
        printf("slow sign=%d state=%u warning=%u speed=%.3f\n",sign,line.state,line.slow,move);
    }
    begin(2400,0);for(int i=0;i<100 && busy();i++)step(0);
    assert(line.state==LINE_STALLED && !move && line.accel==0);
    begin(2400,0);for(int i=0;i<20;i++)step(1);
    assert(move>0);t+=900;Line_Update(move);assert(line.state==LINE_LINK && !move);
    begin(2400,0);q.gap=1;step(0);assert(line.state==LINE_SENSOR);
    begin(2400,0);q.y=.16f;step(0);assert(line.state==LINE_DEVIATION);
    begin(2400,0);for(int i=0;i<20;i++)step(1);
    Line_Stop();Line_Command("K0384");assert(line.state==LINE_CANCEL && !move && !turn);
    puts("PASS CRC, motor, heartbeat, timeout, gap, deviation, cancel");
    for(int sign=-1;sign<=1;sign+=2){
        // 车走出约 3 厘米后撤掉
        begin(sign*1600,0);assert(!line.nudge);
        while(line.state==LINE_ALIGN && t<1000)step(0);
        assert(line.state==LINE_RUN && line.nudge==sign);
        q.x=sign*.02f;step(0);assert(line.nudge==sign);
        q.x=sign*.031f;step(0);assert(!line.nudge);
        q.x=0;step(0);assert(!line.nudge); // 撤掉后不再加回来
        // 车几乎没动（4 秒只挪了约 1 厘米）：4 秒后撤掉
        begin(sign*1600,0);while(line.state==LINE_ALIGN && t<1000)step(0);
        for(int i=0;i<99;i++){q.x+=sign*.0001f;step(0);}
        assert(line.state==LINE_RUN && line.nudge==sign);
        q.x+=sign*.0001f;step(0);assert(!line.nudge);
        // 中途取消立即撤掉
        begin(sign*1600,0);while(line.state==LINE_ALIGN && t<1000)step(0);
        Line_Stop();assert(!line.nudge);
    }
    puts("PASS start nudge: forward, reverse, moved, blocked, cancel");
    for(int sign=-1;sign<=1;sign+=2){
        // amp=0.5 cm：瞬时车速很大但位置基本不动，应报完成；amp=1.5 cm：晃动太大，不报完成
        for(int big=0;big<2;big++){
            float amp=big?.015f:.005f,mid=big?1.6f:1.59f;
            begin(sign*1600,0);while(line.state==LINE_ALIGN && t<1000)step(0);
            for(int i=0;i<40 && busy();i++){
                char msg[8];t+=40;q.ms=t;q.x=sign*(mid+(i&1?amp:-amp));
                sprintf(msg,"K%04X",t&65535);Line_Command(msg);
                Line_Update(i&1?.12f:-.12f);
            }
            if(big)assert(line.state==LINE_SETTLE);
            else assert(line.state==LINE_DONE && !move && !turn);
            Line_Stop();
        }
    }
    puts("PASS finish: done while swaying slightly, not done while swaying widely");
    // 实车：到点后在离目标 1.6～2.4 cm 之间来回晃，以前每晃出 2 cm 就重新计时，拖了 7 秒。
    begin(1600,0);while(line.state==LINE_ALIGN && t<1000)step(0);
    int frames=0;
    for(;frames<60 && busy();frames++){
        char msg[8];t+=40;q.ms=t;q.x=frames==0?1.582f:(frames/10&1?1.624f:1.618f);
        sprintf(msg,"K%04X",t&65535);Line_Command(msg);Line_Update(0);
    }
    assert(line.state==LINE_DONE && frames<35);
    printf("PASS finish near the 2 cm edge: done after %.1f s\n",frames*.04f);
}

