#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "app_line.c"
#include "app_path.c"
static Pose q;
static PitchSnapshot pitch={{0},2,1,0,0};
static uint32_t t;
static float move,turn;
uint32_t GetTick(void){return t;}
const Pose *Pose_Read(void){return &q;}
const PitchSnapshot *Pitch_Read(void){return &pitch;}
uint8_t App_MPU6050_SampleValid(void){return 1;}
uint8_t App_Motor_IsRequested(void){return 1;}
void App_Control_SetMoveSpeed(float x){move=x;}
void App_Control_SetTurnSpeed(float x){turn=x;}

static void init(void){
    Line_Clear();t=100;q=(Pose){0,0,0,t,1,0,0,1};measured=0;
    for(int i=8;i>=0;i--){q.ms=t=100u-40u*i;Line_Update(0);}
}
static void command(int mm,int deg,int speed){
    char cmd[24];init();
    sprintf(cmd,"L%04X%04X0064",(unsigned)(uint16_t)mm,0x1000|2048|(speed<<9)|(deg+180));
    sprintf(cmd+13,"%04X",crc16(cmd));
    Line_Command(cmd);
}
static float noise(float a){return a*(2.0f*rand()/RAND_MAX-1);}
// 简化小车：速度慢半拍且起步有延迟，实际转向为指令的 turnGain 倍。不是实车模型。
typedef struct {float x,y,yaw,v,w,wait,worst;} Car;
static int drive_car(Car *c,float mm,float deg,float turnGain,float delay,int stuck,int heartbeat){
    float r=fabsf(mm)*.001f,side=mm>0?1:-1,h=deg*.01745329f;
    float cx=-side*r*sinf(h),cy=side*r*cosf(h); // 圆心
    int k;
    for(k=0;k<2500 && busy();k++){
        char msg[8];t+=40;q.ms=t;
        q.x=c->x+noise(.004f);q.y=c->y+noise(.004f);q.yaw=c->yaw*57.29578f+noise(.3f);
        if(q.yaw>180)q.yaw-=360;
        if(q.yaw< -180)q.yaw+=360;
        if(heartbeat || k<100){sprintf(msg,"K%04X",t&65535);Line_Command(msg);}
        Line_Update(c->v+noise(.1f));
        assert(fabsf(turn)<=TURN_CMD_MAX+.0001f && move>=-.0001f && move<=.2001f);
        c->wait=move>0?c->wait+.04f:0;
        float goal=(!stuck && c->wait>delay)?move:0;
        c->v+=(goal-c->v)*.04f/.6f;
        c->w+=(turn*turnGain-c->w)*.04f/.2f;
        c->yaw+=c->w*.04f;c->x+=c->v*cosf(c->yaw)*.04f;c->y+=c->v*sinf(c->yaw)*.04f;
        if(line.state==LINE_RUN){
            float off=fabsf(sqrtf((c->x-cx)*(c->x-cx)+(c->y-cy)*(c->y-cy))-r);
            if(off>c->worst)c->worst=off;
        }
    }
    return k;
}
int main(void){
    int radius[]={800,-800,400,1600,-1600};
    int degs[]={0,0,90,-90,180};
    int bad=0;
    for(int sp=0;sp<4;sp++)for(int i=0;i<5;i++)for(float gain=.25f;gain<.36f;gain+=.05f)for(int d=0;d<=4;d+=2){
        command(radius[i],degs[i],sp);assert(line.state==LINE_WAIT);
        Car c={0};c.yaw=degs[i]*.01745329f;
        int k=drive_car(&c,radius[i],degs[i],gain,d,0,1);
        float r=abs(radius[i])*.001f,side=radius[i]>0?1:-1,h=degs[i]*.01745329f;
        float ex=r*cosf(h)-side*r*sinf(h),ey=r*sinf(h)+side*r*cosf(h);
        float end=sqrtf((c.x-ex)*(c.x-ex)+(c.y-ey)*(c.y-ey));
        if(line.state!=LINE_DONE || end>.12f || c.worst>.08f)bad++;
        if(gain>.29f && gain<.31f && d==2)
            printf("r=%5d heading=%4d v=%.2f state=%d time=%4.1fs max_off=%.3f end_err=%.3f\n",
                   radius[i],degs[i],.05f*(sp+1),line.state,k*.04f,c.worst,end);
        assert(move==0 && turn==0);
    }
    printf("cases outside limits: %d / 180\n",bad);
    assert(bad==0);
    // 实车记录里的起步方式：卡住 4 秒，然后猛冲到 0.3 m/s，约 1 秒后恢复正常。
    int lr[]={800,-800,400,-400};
    for(int i=0;i<4;i++){
        command(lr[i],0,3);
        Car c={0};float yawStuck=0,go=0;
        for(int k=0;k<2500 && busy();k++){
            char msg[8];t+=40;q.ms=t;q.x=c.x;q.y=c.y;q.yaw=c.yaw*57.29578f;
            sprintf(msg,"K%04X",t&65535);Line_Command(msg);
            Line_Update(c.v);
            c.wait=move>0?c.wait+.04f:0;
            float goal=c.wait>4?move:0;
            if(c.wait>4 && go<1){go+=.04f;goal=.3f;}
            c.v+=(goal-c.v)*.04f/.3f;
            c.w+=(turn*.30f-c.w)*.04f/.2f;
            c.yaw+=c.w*.04f;c.x+=c.v*cosf(c.yaw)*.04f;c.y+=c.v*sinf(c.yaw)*.04f;
            if(c.wait>0 && c.wait<=4)yawStuck=fabsf(c.yaw)*57.29578f;
        }
        float r=abs(lr[i])*.001f,side=lr[i]>0?1:-1;
        float end=sqrtf((c.x-r)*(c.x-r)+(c.y-side*r)*(c.y-side*r));
        printf("lunge r=%5d state=%d turned_while_stuck=%.1fdeg end_heading=%.0fdeg end_err=%.3f\n",
               lr[i],line.state,yawStuck,c.yaw*57.29578f,end);
        if(!getenv("STRICT"))assert(line.state==LINE_DONE && yawStuck<3 && end<.12f);
    }
    // 异常情况都必须停车。
    Car c={0};command(800,0,1);drive_car(&c,800,0,.3f,0,1,1);
    printf("stuck: state=%d\n",line.state);assert(line.state==LINE_STALLED && !move && !turn);
    c=(Car){0};command(800,0,1);drive_car(&c,800,0,-.3f,0,0,1);
    printf("turn sign reversed: state=%d\n",line.state);
    assert((line.state==LINE_DEVIATION || line.state==LINE_STALLED) && !move && !turn);
    c=(Car){0};command(800,0,1);drive_car(&c,800,0,.3f,0,0,0);
    printf("link lost: state=%d\n",line.state);assert(line.state==LINE_LINK && !move && !turn);
    command(800,0,1);Line_Stop();assert(line.state==LINE_CANCEL && !move);
    command(300,0,1);assert(line.state==0);
    command(2100,0,1);assert(line.state==0);
    puts("PASS arc mode: left, right, speeds, stuck, wrong turn, link loss, cancel, range");
    return 0;
}
