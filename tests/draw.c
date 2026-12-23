// 手画路线：电脑分包上传点，车端核对后照着走。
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
// 和电脑端 DrawnPath.cs 的打包方式一致。
static void packet(char *s,int index,const int *x,const int *y,int n){
    sprintf(s,"P%02X",index);
    for(int i=index;i<index+2;i++)
        if(i<n)sprintf(s+strlen(s),"%03X%03X",x[i]&4095,y[i]&4095);
        else strcat(s,"800800");
    sprintf(s+15,"%04X",crcText(s,15));
}
static uint16_t sumOf(const int *x,const int *y,int n){
    uint16_t c=65535;
    for(int i=0;i<n;i++){
        c=crcByte(c,x[i]&255);c=crcByte(c,(x[i]>>8)&255);
        c=crcByte(c,y[i]&255);c=crcByte(c,(y[i]>>8)&255);
    }
    return c&2047;
}
static void upload_all(const int *x,const int *y,int n){
    char s[24];
    for(int i=0;i<n;i+=2){packet(s,i,x,y,n);Line_Command(s);}
}
static void start(int count,int deg,int speed){
    char cmd[24];
    sprintf(cmd,"L%04X%04X0064",(unsigned)count,0x1000|2048|(speed<<9)|(deg+180));
    sprintf(cmd+13,"%04X",crc16(cmd));
    Line_Command(cmd);
}
static float noise(float a){return a*(2.0f*rand()/RAND_MAX-1);}
// 2026-12-23 实车画的路线（厘米）。起步朝后，需要先掉头；实车掉头时挪了约 15 厘米。
static void uturnCase(float driftX,float driftY,int expectDone){
    static const int X[18]={0,-9,-19,-29,-39,-47,-54,-63,-72,-82,-92,-102,-111,-119,-128,-138,-148,-159};
    static const int Y[18]={0,0,-1,-2,-4,-9,-17,-22,-24,-25,-25,-22,-18,-12,-8,-6,-5,-3};
    init();upload_all(X,Y,18);start(18,-177,2);assert(line.state==LINE_WAIT);
    char msg[8];float speed=0,worst=0;int ran=0;
    for(int k=0;k<1200;k++){
        t+=40;q.ms=t;sprintf(msg,"K%04X",t&65535);Line_Command(msg);
        if(line.state==LINE_ALIGN){
            float done=q.yaw/177.0f;if(done>1)done=1;
            q.x=driftX*done;q.y=driftY*done;          // 边转边挪
            q.yaw+=turn*.04f*16.4f;                   // 实车约 23 度/秒
            if(q.yaw>180)q.yaw-=360;
        }else if(line.state==LINE_RUN || line.state==LINE_SETTLE){
            ran=1;
            speed+=(move-speed)*.1f;
            q.x+=speed*.04f*cosf(q.yaw*.017453293f);
            q.y+=speed*.04f*sinf(q.yaw*.017453293f);
            q.yaw+=turn/TURN_SCALE*57.29578f*.04f;
            if(q.yaw>180)q.yaw-=360;
            if(q.yaw<-180)q.yaw+=360;
            if(Path_Progress()>.7f){
                float best=9;
                for(int i=0;i<17;i++){
                    float ax=X[i]*.01f,ay=Y[i]*.01f,dx=X[i+1]*.01f-ax,dy=Y[i+1]*.01f-ay;
                    float u=((q.x-ax)*dx+(q.y-ay)*dy)/(dx*dx+dy*dy);u=u<0?0:u>1?1:u;
                    float e=hypotf(q.x-ax-u*dx,q.y-ay-u*dy);if(e<best)best=e;
                }
                if(best>worst)worst=best;
            }
        }
        Line_Update(speed);
        if(!busy())break;
    }
    printf("u-turn drift (%.2f, %.2f) m: state %u, after 0.7 m furthest from route %.0f cm, end (%.2f, %.2f)\n",
           driftX,driftY,line.state,worst*100,q.x,q.y);
    if(expectDone)assert(line.state==LINE_DONE && ran && worst<.10f);
    else assert(line.state==LINE_DEVIATION && !ran);
}
int main(void){
    uturnCase(-.02f,-.15f,1);   // 实车第一次
    uturnCase(.12f,-.09f,1);    // 实车第二次
    uturnCase(.14f,.14f,1);     // 更差一点：挪了 20 厘米
    uturnCase(.20f,-.20f,0);    // 挪了 28 厘米：仍然放弃
    // S 形路线：长 2.4 m，左右摆 0.3 m，点距约 0.1 m。
    int x[64],y[64],n=0;
    for(int i=0;i<=28;i++){
        float k=i/28.0f;
        x[n]=(int)lroundf(240*k);y[n]=(int)lroundf(30*sinf(6.2831853f*k));n++;
    }
    int deg=(int)lroundf(atan2f((float)y[2],(float)x[2])*57.29578f);
    char s[24];
    // 电脑端生成的样例包，保证两边格式一致。
    init();Line_Command("P0000000000A00067F2");
    assert(uploaded==2 && line.mm==2 && line.state==LINE_IDLE);
    // 校验错、跳号、重发、起点不是原点、点距过大，都不能被接受。
    init();packet(s,0,x,y,n);s[15]^=1;Line_Command(s);assert(!uploaded);
    packet(s,2,x,y,n);Line_Command(s);assert(!uploaded);
    packet(s,0,x,y,n);Line_Command(s);assert(uploaded==2);
    packet(s,4,x,y,n);Line_Command(s);assert(uploaded==2);
    packet(s,2,x,y,n);Line_Command(s);Line_Command(s);assert(uploaded==4 && line.config==sumOf(x,y,4));
    {int bx[2]={5,15},by[2]={0,0};packet(s,0,bx,by,2);Line_Command(s);assert(!uploaded);}
    {int bx[2]={0,60},by[2]={0,0};packet(s,0,bx,by,2);Line_Command(s);assert(uploaded==1);}
    // 点数和车里实际收到的不一致：拒绝启动。
    init();upload_all(x,y,n);assert(uploaded==n && line.config==sumOf(x,y,n));
    start(n-1,deg,2);assert(line.state==LINE_REFUSED && !move);
    // 照着走到终点。小车模型很简单，不代表实车。起步不原地对准，头几厘米会偏出路线一些。
    int bad=0;
    for(int sp=1;sp<4;sp++)for(float gain=.25f;gain<.36f;gain+=.05f)for(int d=0;d<=4;d+=2){
        init();upload_all(x,y,n);start(n,deg,sp);assert(line.state==LINE_WAIT);
        float cx=0,cy=0,yaw=0,v=0,w=0,wait=0,worst=0;
        for(int k=0;k<3000 && busy();k++){
            char msg[8];t+=40;q.ms=t;
            q.x=cx+noise(.003f);q.y=cy+noise(.003f);q.yaw=yaw*57.29578f+noise(.3f);
            sprintf(msg,"K%04X",t&65535);Line_Command(msg);
            Line_Update(v+noise(.08f));
            // 行驶中收到上传包必须忽略。
            if(k==100){packet(s,0,x,y,n);Line_Command(s);assert(uploaded==n);}
            wait=move>0?wait+.04f:0;
            v+=((wait>d?move:0)-v)*.04f/.8f;
            w+=(turn*gain-w)*.04f/.2f;
            yaw+=w*.04f;cx+=v*cosf(yaw)*.04f;cy+=v*sinf(yaw)*.04f;
            if(line.state==LINE_RUN){
                float off=fabsf(cy-.3f*sinf(6.2831853f*cx/2.4f));
                if(off>worst)worst=off;
            }
        }
        if(line.state!=LINE_DONE || hypotf(cx-2.4f,cy)>.08f || worst>.10f)bad++;
        assert(!move && !turn);
    }
    printf("draw cases outside limits: %d / 27\n",bad);
    assert(bad==0);
    // 起步方向差得不多时边走边拐，差得多时仍先原地对准。
    init();upload_all(x,y,n);start(n,deg,2);assert(line.state==LINE_WAIT && heading==0);
    init();upload_all(x,y,n);start(n,150,2);assert(line.state==LINE_WAIT && heading==150);
    // 路线上的急弯：目标点在侧面时继续前进，只有到了身后才原地掉头。
    Path_Clear();Path_Add(0,0);Path_Add(1,0);Path_Start(.15f);
    {PathCmd a=Path_Step(0,0,-100,.15f);assert(a.v>0 && a.turn>1.0f);
     a=Path_Step(0,0,-100,0);assert(a.v>0 && a.turn==0);
     a=Path_Step(0,0,-150,.15f);assert(a.v==0 && a.turn>0);}
    // 圆弧会覆盖上传的路线，之后必须重新上传。
    init();upload_all(x,y,n);start(800,0,2);assert(line.state==LINE_WAIT && !uploaded);
    Line_Stop();start(n,deg,2);assert(line.state==LINE_REFUSED);
    puts("PASS drawn path: packets, checksum, refusal, following, arc override");
    return 0;
}
