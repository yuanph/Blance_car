#include <stdio.h>
#include <assert.h>
#include "app_pose.c"
static uint16_t l=65530,r=65530;
static uint8_t flags=4;
static uint32_t z=0;
static PitchSnapshot angles={{0},2,1,0,0};
const PitchSnapshot *Pitch_Read(void){return &angles;}
uint8_t App_MPU6050_SampleValid(void){return 1;}
uint8_t App_MPU6050_YawFlags(void){return flags;}
float App_MPU6050_YawOffset(void){return 0;}
uint32_t App_MPU6050_YawSum(void){return z;}
uint16_t App_Encoder_CountL(void){return l;}
uint16_t App_Encoder_CountR(void){return r;}
static void sample(uint32_t ms){cycles=7;Pose_Update(ms);}
int main(void){
    sample(0);
    l+=1787;r+=1787;sample(40);
    float expected=1787*2*3.14159265359*.032*1500/(22*30613);
    printf("1787 counts x=%.9f m y=%.9f m\n",pos.x,pos.y);
    assert(fabsf(pos.x-expected)<1e-6f && pos.y==0);
    l-=1787;r-=1787;sample(80);
    assert(fabsf(pos.x)<1e-6f);
    // 原地 90 度，左右轮对转，陀螺和编码器差异小于 1 个脉冲。
    for(int i=1;i<=10;i++){
        l+=28;r-=28;z+=29491;sample(80+i*40);
        assert(!pos.rejected);
    }
    l+=1787;r+=1787;sample(520);
    printf("turn yaw=%.6f x=%.6f y=%.6f\n",pos.yaw,pos.x,pos.y);
    assert(fabsf(pos.x)<.003 && fabsf(pos.y-expected)<.0001);
    flags+=8;sample(560);assert(pos.gap);
    Pose_Zero();sample(565);assert(pos.epoch==2 && !pos.gap && pos.x==0 && pos.y==0 && pos.yaw==0);
    integrate(60,-60,0,.04f,0);assert(pos.rejected);
    puts("PASS wrap, reverse, turn, gap, origin, wheel rejection");
}

