#include <stdio.h>
#include <assert.h>
#include "app_pitch.c"
static uint8_t motor;
uint8_t App_Motor_IsRequested(void){return motor;}
static void step(float rate,float y,float v) {
    Pitch_Update(2.5f,rate,0,y,1,qatan2(y,1)*57.2957795f,v,1);
}
int main(void){
    assert(!Pitch_Select(1) && Pitch_Read()->active==2);
    // A 1 deg/s rate predicts .005 deg, P = .25+.005^2*.25+.02*.005
    step(1,0,0);
    assert(fabsf(kf[0].angle-.005f/1.25010625f)<1e-7f);
    for(int i=0;i<12000;i++)step(.5f,0,0);
    printf("stationary bias=%.8f angle=%.8f\n",kf[0].bias,kf[0].angle);
    assert(fabsf(kf[0].angle)<.001f && fabsf(kf[0].bias-.5f)<.001f);
    for(int i=0;i<4;i++){
        assert(Pitch_Select(i) && out.active==i);
        motor=1;
        for(int j=0;j<4;j++) assert(!Pitch_Select(j) && out.active==i);
        motor=0;
    }
    assert(!Pitch_Select(4) && out.active==3);
    // 0.045 m/s in 5 ms, derivative LP alpha=1/9: 1 m/s2.
    step(.5f,1.0f/9.81f,.045f);
    assert(fabsf(accel-1)<.0001f && out.compensated && out.adaptive);
    printf("pulse A=%f B=%f C=%f D=%f\n",out.deg[0],out.deg[1],out.deg[2],out.deg[3]);
    assert(out.deg[0]==2.5f && out.deg[1]>out.deg[2] && out.deg[2]>out.deg[3]);
    step(0,-.3f,.09f);
    assert(!out.compensated);
    float old=out.deg[2];
    Pitch_Update(2.5f,50,0,0,1,0,0,0);
    assert(!out.ready && out.deg[2]==old && !Pitch_Select(2));
    assert(Pitch_Select(0));
    // Synthetic display fixture. Actual estimator outputs, deliberately no motor control.
    FILE *fp=fopen("demo_pitch.txt","wx");assert(fp);
    float cf=0,last=0,speed=0;
    for(int i=0;i<1800;i++){
        float t=(i-800)*.005f;
        float angle=t<=0?0:4.0f*sinf(t*3.0f);
        float a=t>0?1.3f*sinf(5*t):0;
        speed+=a*.005f;
        float y=sinf(angle*.017453293f)+a/9.81f;
        float z=cosf(angle*.017453293f);
        float meas=qatan2(y,z)*57.29578f;
        float rate=(angle-last)*200+.5f;
        cf=.99f*(cf+.005f*rate)+.01f*meas;
        Pitch_Update(cf,rate,0,y,z,meas,speed,1);
        last=angle;
        if(i>=800 && !(i%8))
            fprintf(fp,"%d %d %d %d %d %d\n",5*i,(int)roundf(cf*100),(int)roundf(out.deg[1]*100),
                    (int)roundf(out.deg[2]*100),(int)roundf(out.deg[3]*100),18+32*out.adaptive+64*out.compensated);
    }
    fclose(fp);
    puts("PASS bias, hand prediction, adaptive update, compensation gate, invalid IMU, motor interlock");
}
