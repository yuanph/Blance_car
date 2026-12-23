#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <assert.h>
#include <string.h>
#include "app_control.h"
#include "app_motor.h"
#include "app_telemetry.c"
#include "app_control.c"

Registers hw[5];
static uint32_t now;
static uint32_t trip_ms=UINT32_MAX; static unsigned pwm_count, speed_reads, control_count;
static float pwm_l, pwm_r;
uint32_t GetTick(void) { return now; }
uint64_t GetUs(void) { ++control_count; return (uint64_t)now*1000u; }
float App_Encoder_GetSpeed_L(void) { ++speed_reads; return 2; }
float App_Encoder_GetSpeed_R(void) { ++speed_reads; return 4; }
uint16_t App_Encoder_CountL(void) {return 65534;}
uint16_t App_Encoder_CountR(void) {return 3;}
uint32_t App_MPU6050_YawSum(void) {return (uint32_t)-5000;}
uint8_t App_MPU6050_YawFlags(void) {return 4;}
float App_MPU6050_YawOffset(void) {return -0.375f;}
float App_Encoder_Getpos_L(void) { return 123; }
float App_Encoder_Getpos_R(void) { return -99; }
float App_bat_Get(void) { return 8; }
void App_PWM_Cmd(uint8_t on) {
    if(on) {
        assert(pwm_l==0 && pwm_r==0);
        GPIOA->ODR |= GPIO_Pin_1;
    } else {
        if(GPIOA->ODR & GPIO_Pin_1) trip_ms=now;
        GPIOA->ODR &= ~GPIO_Pin_1;
    }
}
void App_PWM_Set_L(float p) { ++pwm_count; pwm_l=p; }
void App_PWM_Set_R(float p) { pwm_r=p; }
static uint8_t sample_ok=1;
uint8_t App_MPU6050_SampleValid(void) { return sample_ok; }
float App_MPU6050_GetAccelPitch(void) {return -26.56505f;}
float App_MPU6050_GetPitch(void) { return 2.5f; }
float App_MPU6050_GetRoll(void) { return -1; }
float App_MPU6050_GetYaw(void) { return 1; }
float App_MPU6050_GetTemperature(void) { return 25; }
float App_MPU6050_GetAx(void) { return .25f; }
float App_MPU6050_GetAy(void) { return -.5f; }
float App_MPU6050_GetAz(void) { return 1; }
float App_MPU6050_GetGx(void) { return 0; }
float App_MPU6050_GetGy(void) { return -2; }
float App_MPU6050_GetGz(void) { return 5; }

int main(int argc,char **argv)
{
    assert(argc==3);
    const int enabled=atoi(argv[1]);
    if(enabled==10){
        // 直接调用项目速度环，以静止速度模拟未起步。基准积分 0.037，新增积分上限 0.100。
        App_Control_Init();
        LineInfo *scenario=(LineInfo *)Line_Read();
        for(int sign=-1; sign<=1; sign+=2){
            App_Control_Reset();
            now=95;velocityOutput(0);pid_velocity.error_int_k_1=.037f;
            now=100;velocityOutput(0);
            scenario->state=LINE_RUN;scenario->accel=.0625f*sign;
            App_Control_SetMoveSpeed(.01f*sign);
            now+=5;
            float a=velocityOutput(0);
            assert(fabsf(a-(.037f+sign*(.015f+.000025f+.0625f)))<1e-6f);
            scenario->accel=0;App_Control_SetMoveSpeed(.10f*sign);
            for(int j=0;j<800;j++){now+=5;velocityOutput(0);}
            float before=pid_velocity.error_int_k_1;
            assert(fabsf(before-(.037f+.3f*sign))<1e-6f);
            scenario->accel=.2f*sign;scenario->correction=.2f*sign;
            now+=5;
            float capped=velocityOutput(0);
            assert(fabsf(capped-(before+sign*(.15f+.25f)))<1e-6f);
            Line_Stop();
            assert(scenario->correction==0 && scenario->accel==0);
            now+=5;float out=velocityOutput(0);
            assert(fabsf(out-.037f)<1e-6f && pid_velocity.setpoint==0);
            printf("PASS stalled sign=%d before=%.6f restored=%.6f sp=%.6f\n",sign,before,out,pid_velocity.setpoint);
        }
        // 圆弧模式超速清欠账：同样的输入，只比较 curve=0 和 curve=1 的积分差。
        {
            const float speeds[]={.40f,.25f,.40f},extra[]={.2f,.2f,.0005f},want[]={.0014f,0,0};
            for(int c=0;c<3;c++){
                float got[2];
                for(int k=0;k<2;k++){
                    App_Control_Reset();scenario->state=LINE_IDLE;
                    now+=5;velocityOutput(0);pid_velocity.error_int_k_1=0;
                    scenario->state=LINE_RUN;scenario->curve=(uint8_t)k;scenario->accel=scenario->correction=0;
                    App_Control_SetMoveSpeed(.2f);
                    now+=5;velocityOutput(.2f);
                    pid_velocity.error_int_k_1=lineBase+extra[c];pid_velocity.last_error=.2f-speeds[c];
                    now+=5;velocityOutput(speeds[c]);got[k]=pid_velocity.error_int_k_1;
                }
                float diff=got[0]-got[1];
                if(c<2)assert(fabsf(diff-want[c])<1e-6f);
                else assert(got[1]>=lineBase-.0011f && diff>=0); // 不会清到基准以下
                printf("PASS arc drain case %d: diff=%.6f\n",c,diff);
            }
            scenario->state=LINE_IDLE;scenario->curve=0;
        }
        // 起步推力：按设定速度逐渐加到上限，撤掉时 0.3 s 回零，复位立即清零。
        for(int sign=-1;sign<=1;sign+=2){
            App_Control_Reset();scenario->nudge=(int8_t)sign;
            float a=0,full=sign*START_NUDGE_MAX_DEG*0.0174533f;
            const int up=(int)(START_NUDGE_MAX_DEG/START_NUDGE_DEG_PER_S/.005f);
            for(int j=0;j<up/2;j++)a=startNudge();
            assert(fabsf(a-.5f*full)<1e-4f);
            for(int j=0;j<up/2+2;j++)a=startNudge();
            assert(fabsf(a-full)<1e-6f);
            scenario->nudge=0;
            for(int j=0;j<30;j++)a=startNudge();
            assert(fabsf(a-.5f*full)<1e-4f);
            for(int j=0;j<31;j++)a=startNudge();
            assert(a==0);
            scenario->nudge=(int8_t)sign;startNudge();App_Control_Reset();scenario->nudge=0;
            assert(startNudge()==0);
        }
        puts("PASS start nudge ramp");
        return 0;
    }
    if(enabled==9){
        assert(Pitch_Read()->active==2);
        App_Control_Init();App_Motor_Init();App_Telemetry_Init();
        for(now=0;now<1100;now+=5) App_Control_Proc();
        for(int i=0;i<4;i++){
            assert(Pitch_Select(i));
            App_Motor_Cmd(1); App_Control_Reset();
            assert(!Pitch_Select((i+1)%4));
            state=HAVE_MOTOR; App_Control_Proc(); now+=5;
            assert(state==COLLECT && App_Motor_IsRequested());
            float actual=(frame.angle_sp-frame.angle_err)*57.29578f;
            assert(fabsf(actual-Pitch_Read()->deg[i])<.0001f);
            collect();
            assert(fabsf(frame.pitch-actual)<.0001f);
            printf("feedback=%c PID_angle_deg=%.6f\n",'A'+i,actual);
            App_Motor_Cmd(0);App_Control_Reset();
        }
        App_Motor_Cmd(1);sample_ok=0;App_Control_Proc();
        assert(!App_Motor_IsRequested());
        puts("PASS actual PID feedback routing and invalid IMU start");
        return 0;
    }
    FILE *wave=fopen(argv[2],"wbx");
    assert(wave);
    App_Control_Init(); App_Motor_Init(); assert(Pitch_Select(0)); App_Motor_Cmd(1); App_Control_SetMoveSpeed(.2f);
    pwm_count=0;
    if(enabled) App_Telemetry_Init();
    unsigned frames=0,chunks=0,complete=0;
    uint32_t previous_start=0;
    unsigned char wire[200];
    TelemetryFrame saved={0};
    FastFrame saved_fast={0};
    for(now=0;now<60500;now++){
        if(enabled>=2 && now==499) App_Telemetry_SetFast(enabled-1);
        /* Exactly one pass per synthetic ms plus idle passes. */
        for(int pass=0;pass<20;pass++){
            App_Motor_Proc(); App_Control_Proc();
            if(!enabled) continue;
            if(state==SENDING) {
                assert(!memcmp(&saved,&frame,sizeof(frame)));
                if(fast) assert(!memcmp(&saved_fast,&brief,sizeof(brief)));
                if(now-started>=21) DMA1->ISR=DMA_ISR_TCIF2;
            }
            int was_sending=state==SENDING;
            unsigned old_offset=offset;
            App_Telemetry_Proc();
            if(state==SENDING && (!was_sending || old_offset!=offset)){
                DMA1->ISR=0;
                if(chunks) assert(fast ? now-previous_start==40 : now-previous_start>=45);
                previous_start=now;
                assert(DMA1_Channel2->CNDTR==20 && (DMA1_Channel2->CCR&DMA_CCR1_EN));
                if(enabled>=2){
                    assert(fast && offset==0 && DMA1_Channel2->CMAR==(uint32_t)(uintptr_t)&brief);
                    saved=frame; saved_fast=brief; chunks++; frames++; complete++;
                    assert((enabled>=7 ? (uint32_t)(500+(frames-1)*40-brief.tick)<40 : brief.tick==500+(frames-1)*40) && brief.seq==(uint8_t)frames);
                    if(enabled==8){
                        assert(brief.sync[1]==(frames%5==0?0x62:frames%5==2?0x63:0x61));
                        if(frames==37){
                            // 测试桩的轮速固定为 2 和 4 rad/s。
                            int16_t v[4];memcpy(v,(uint8_t *)&brief+8,8);
                            // 两轮平均 3 rad/s；传感器测试桩是固定值，平均后应等于原值。
                            assert(v[1]==300);
                            assert(v[0]==quantize((frame.target_l+frame.target_r)*50,32767));
                            assert(abs(v[2]-quantize(App_MPU6050_GetGx()*100,32767))<=1);
                            assert(abs(v[3]-(-2657))<=1);
                            assert((int8_t)((uint8_t *)&brief)[16]==quantize(frame.pwm_l,100));
                            assert((int8_t)((uint8_t *)&brief)[17]==quantize(frame.pwm_r,100));
                            FILE *file=fopen("motor.bin","wbx"); assert(file);
                            fwrite(&brief,1,20,file); fclose(file);
                        }
                        if(frames==39 || frames==40){
                            FILE *file=fopen(frames==39?"line.bin":"loop.bin","wbx"); assert(file);
                            fwrite(&brief,1,20,file); fclose(file);
                        }
                        continue;
                    }
                    if(enabled==7){
                        assert(brief.sync[1]==0x60);
                        if(frames==40){
                            assert((brief.flags&2)!=0);
                            FILE *file=fopen("pose.bin","wbx"); assert(file);
                            fwrite(&brief,1,20,file); fclose(file);
                        }
                        continue;
                    }
                    if(enabled==6){
                        assert(brief.sync[1]==0x5f && brief.pitch_cdeg==250 && brief.gx_ddeg_s==-2657);
                        assert((brief.flags&15)==(now<trip_ms?3:2));
                        if(frames==1){
                            FILE *fixture=fopen("pitch.bin","wbx"); assert(fixture);
                            assert(fwrite(&brief,1,20,fixture)==20); fclose(fixture);
                        }
                        continue;
                    }
                    if(enabled==5){
                        assert(brief.sync[1]==0x5e && brief.flags==(now<trip_ms?7:6));
                        if(frames==1){
                            FILE *fixture=fopen("yaw.bin","wbx"); assert(fixture);
                            assert(fwrite(&brief,1,20,fixture)==20); fclose(fixture);
                        }
                        continue;
                    }
                    if(enabled==4){
                        assert(brief.sync[1]==0x5d && brief.pitch_cdeg==250);
                        if(now>=trip_ms) assert(brief.gx_ddeg_s==-32768); else assert(abs(brief.gx_ddeg_s-(int)roundf(frame.angle_sp*5729.57795f))<=1);
                        if(frames==1){
                            FILE *fixture=fopen("track.bin","wbx"); assert(fixture);
                            assert(fwrite(&brief,1,20,fixture)==20); fclose(fixture);
                        }
                        continue;
                    }
                    if(enabled==3){
                        assert(brief.sync[1]==0x5c && ((unsigned char*)&brief)[15]==200);
                        if(frames==1){
                            FILE *fixture=fopen("wheel.bin","wbx"); assert(fixture);
                            assert(fwrite(&brief,1,20,fixture)==20); fclose(fixture);
                        }
                        continue;
                    }
                    assert(brief.pitch_cdeg==250 && brief.gx_ddeg_s==0 && brief.speed_mm_s==96);
                    assert(brief.speed_pct==(now<trip_ms?29:0) && brief.turn_pct==0 && (brief.flags&3)==(now<trip_ms?3:2));
                    if(frames==1){
                        FILE *fixture=fopen("fast.bin","wbx"); assert(fixture);
                        assert(fwrite(&brief,1,sizeof(brief),fixture)==20); fclose(fixture);
                    }
                    continue;
                }
                assert(offset==(chunks%10)*20);
                assert(DMA1_Channel2->CMAR==(uint32_t)(uintptr_t)((uint8_t *)&frame+offset));
                memcpy(wire+offset,(const uint8_t *)&frame+offset,20);
                ++chunks;
                if(offset==180) {
                    assert(!memcmp(wire,&saved,200));
                    ++complete;
                }
                if(offset!=0) continue;
                saved=frame; ++frames;
                assert(frame.sequence==frames && frame.tick_ms==frames*500+5+(trip_ms==frames*500+5?5:0));
                assert(frame.control_us==(trip_ms==frames*500+5?10000:5000) && frame.control_max_us==((frame.tick_ms-trip_ms)<500?10000:5000) && frame.motor_max_ms==1);
                if(frames==1){
                    assert(frame.sequence==1 && frame.tick_ms==505 && frame.battery==8);
                    /* (2+4)/2 * 0.032 = 0.096 m/s, 0.2 - 0.096 = 0.104. */
                    assert(fabsf(frame.speed-.096f)<1e-6f && fabsf(frame.speed_err-.104f)<1e-6f);
                    assert(frame.pitch==2.5f && frame.target_l-frame.motor_l==frame.err_l);
                    assert(frame.control_l==2 && frame.control_r==4 && (frame.flags&3)==3);
                    FILE *fixture=fopen("frame.bin","wbx"); assert(fixture);
                    assert(fwrite(&frame,1,sizeof(frame),fixture)==200); fclose(fixture);
                }
            }
        }
        fwrite(&pwm_l,sizeof(float),1,wave); fwrite(&pwm_r,sizeof(float),1,wave);
    }
    fclose(wave);
    /* Current guard adds one explicit zero PWM on trip. */ assert(!App_Motor_IsRequested() && pwm_count==60501 && control_count==12100 && speed_reads==145200);
    printf("telemetry=%d motor=%u control=%u encoder_reads=%u\n",enabled,pwm_count,control_count,speed_reads);
    if(enabled>=2){
        assert(frames==1500 && complete==1500 && chunks==1500 && skipped==0 && dma_errors==0);
        assert(quantize(-12.5f,100)==-13 && quantize(101,100)==100 && quantize(NAN,100)==-128);
        assert(quantize(-40000,32767)==-32767);
        printf("FAST frames=%u chunks=%u period_ms=40 skipped=%u errors=%u buffer_immutable=PASS\n",frames,chunks,skipped,dma_errors);
    }
    if(enabled==1){
        assert(frames==120 && complete==120 && chunks==1200 && skipped==0 && dma_errors==0);
        printf("DMA frames=%u chunks=%u skipped=%u errors=%u buffer_immutable=PASS\n",frames,chunks,skipped,dma_errors);
        /* Inject a late start straddling the next slot, then stall the DMA. */
        offset=0; start_chunk(now-10); DMA1->ISR=0;
        App_Telemetry_Proc(); assert(skipped==1 && state==SENDING);
        now+=90; App_Telemetry_Proc(); assert(state==IDLE && dma_errors==1);
        assert(!(DMA1_Channel2->CCR&DMA_CCR1_EN));
        start_chunk(now); DMA1->ISR=DMA_ISR_TEIF2;
        now+=45; App_Telemetry_Proc(); assert(state==IDLE && dma_errors==2);
        last_request=UINT32_MAX-450u;
        start_chunk(UINT32_MAX-20u); DMA1->ISR=DMA_ISR_TCIF2;
        now=23; App_Telemetry_Proc(); assert(offset==0);
        now=24; App_Telemetry_Proc(); assert(offset==20 && started==24);
        now=430; DMA1->ISR=DMA_ISR_TEIF2; App_Telemetry_Proc();
        assert(state==REQUEST && frame.skipped==1);
        puts("PASS busy, transfer error, stall recovery, tick wrap, hand values");
    }
    return 0;
}








