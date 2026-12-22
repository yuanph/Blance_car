#define main pose_tests
#include "pose.c"
#undef main
int main(int argc,char **argv){
    unsigned ms,L,R,Z,n=0,rejects=0;
    if(argc==1){
        while(scanf("%u %u %u %u",&ms,&L,&R,&Z)==4){
            l=L;r=R;z=Z;sample(ms);n++;rejects+=pos.rejected;
        }
        printf("raw25 n=%u yaw=%.6f bias=%.6f rejects=%u\n",n,pos.yaw,bias,rejects);
        return n==0;
    }
    sample(0);
    // 模拟设原点前已经学错零偏，轮子只有同步平衡动作。
    bias=-15;b=.002f;Pose_Zero();sample(40);
    for(int i=1;i<=215;i++){
        int d=i%2?2:-2;
        l+=d;r+=d;sample(40+i*40);rejects+=pos.rejected;
    }
    printf("synthetic 8.6s yaw=%.6f bias=%.6f rejects=%u\n",pos.yaw,bias,rejects);
    return 0;
}
