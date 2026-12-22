#define main pose_tests
#include "pose.c"
#undef main
int main(void){
    for(int j=-2;j<=2;j++){
        pos=(Pose){0};bias=15*j;sample(0);
        b=.002f;
        for(int i=1;i<=1500;i++){
            int d=i%2?2:-2;
            l+=d;r+=d;sample(i*40);
            if(i==215)printf("bad bias=%d yaw8.6=%.6f ",15*j,pos.yaw);
        }
        printf("yaw60=%.6f bias=%.6f\n",pos.yaw,bias);
        assert(fabsf(pos.yaw)<.01f && fabsf(bias)<.01f);
    }
    for(int i=0;i<100;i++)integrate(1,0,.16036f,.04f,0);
    printf("slow turn %.6f\n",pos.yaw);
    assert(fabsf(pos.yaw-16.036f)<.05f);
    integrate(0,0,5,.04f,0);
    assert(pos.rejected && fabsf(pos.yaw-21.036f)<.05f);
    puts("PASS bias recovery, slow turn and gyro-only abrupt turn");
    return 0;
}
