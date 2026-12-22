// 真实位置记录驱动新控制器；不假设输出会改变已采集的轨迹。
#define main existing
#include "line.c"
#undef main
static void checks(void){
    init();ux=1;uy=0;cruise=.2f;
    // 8 段共 320 ms，要求 32 mm，实走 16 mm，误差 0.05 m/s。
    for(int j=0;j<9;j++){
        history[j].ms=40*j;history[j].x=.002f*j;history[j].command=.1f;
    }
    head=8;
    assert(fabsf(trackingCorrection(.1f)-.075f)<1e-6f);
    assert(trackingCorrection(.04f)==0);
    assert(fabsf(approachSpeed(.30f)-.20f)<1e-6f);
    assert(fabsf(approachSpeed(-.13f)+.10f)<1e-6f);
    puts("PASS 32mm - 16mm over 320ms: +0.075 m/s^2; braking 0.30m at 0.20m/s and 0.13m at 0.10m/s");
}
int main(int argc,char **argv){
    checks();
    for(int i=1;i<argc;i++){
        FILE *f=fopen(argv[i],"r");assert(f);
        Line_Clear();int n=0,st;unsigned ms,brake=0;unsigned flags;float x,y,yaw,d,h,sp,feedback,delta=0,prev=0;
        while(fscanf(f,"%u%f%f%f%f%f%f%d%f%u",&ms,&x,&y,&yaw,&d,&h,&sp,&st,&feedback,&flags)==10){
            t=ms;motor=flags&1;q=(Pose){x,y,yaw,t,(flags>>1)&1,(flags>>2)&1,(flags>>3)&1,flags>>4};
            if(!n++){
                epoch=q.epoch;line.state=LINE_RUN;line.mm=lroundf(d*1000);heading=h;
                ux=cosf(h*.01745329252f);uy=sinf(h*.01745329252f);cruise=sp;
                began=previous=progressTime=t;best=fabsf(d);
            }
            beat=t;
            // 仅核对指令，实际传感器和终点判稳由整车测试验证。
            Line_Update(feedback);
            if(!busy())break;
            if(!brake && fabsf(prev)>=sp && fabsf(move)<sp)brake=t;
            prev=move;
            delta=clamp(line.accel+line.correction,.25f)-line.accel;
        }
        printf("%s samples=%d brake_ms=%u last_extra=%.6f last_sp=%.6f state=%d\n",argv[i],n,brake,delta,move,line.state);
        fclose(f);
    }
}
