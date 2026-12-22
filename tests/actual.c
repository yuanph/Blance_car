// 从日志第一次进入直行处开始。只回放已记录的位姿，不模拟车辆运动。
#define main synthetic_tests
#include "line.c"
#undef main
int main(void){
    unsigned ms,origin,flags,stateCode;
    float x,y,yaw,dist,goal,speed,feedback;
    int trial=0,original=0;
    while(scanf("%u%u%u%u%f%f%f%f%f%f%f",&ms,&origin,&flags,&stateCode,&x,&y,&yaw,&dist,&goal,&speed,&feedback)==11){
        t=ms;q=(Pose){x,y,yaw,t,(flags>>1)&1,(flags>>2)&1,(flags>>3)&1,origin};
        motor=flags&1;
        if(!trial){
            Line_Clear();trial=1;epoch=origin;
            line.mm=lroundf(dist*1000);line.state=LINE_RUN;
            heading=goal;ux=cosf(goal*.01745329252f);uy=sinf(goal*.01745329252f);
            cruise=speed;previous=began=progressTime=t;best=fabsf(dist);
            printf("start=%u speed=%.2f x=%.3f\n",t,speed,x);
        }
        beat=t; // 蓝牙接收端日志没有上行心跳，假设心跳到达，仅测试进度判断。
        Line_Update(feedback);
        if(!original && stateCode==12){
            original=1;
            printf("at_observed_stop=%u recorded=%u replay=%d x=%.3f sp=%.4f\n",t,stateCode,line.state,x,move);
        }
        if(!busy()){printf("replay_exit=%u state=%d sp=%.4f\n",t,line.state,move);return 0;}
    }
    printf("end_of_samples=%u state=%d\n",t,line.state);
}
