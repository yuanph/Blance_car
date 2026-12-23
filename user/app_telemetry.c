#include "app_telemetry.h"
#include "app_pitch.h"
#include "app_pose.h"
#include "app_line.h"
#include <string.h>
#include "delay.h"
#include "app_mpu6050.h"
#include "app_encoder.h"
#include <stddef.h>

/* USART3 TX = DMA1 channel 2. Normal mode, byte transfers, low priority.
 * No TX interrupts, no critical section, one immutable buffer during DMA. */
typedef char check_size[(sizeof(TelemetryFrame)==200 && sizeof(float)==4 &&
    offsetof(TelemetryFrame,ax)==16 && offsetof(TelemetryFrame,crc)==198) ? 1 : -1];

/* Preserve the 200-byte wire format. Space DMA starts without blocking any task. */
enum { PERIOD_MS=500, FAST_MS=40, CRC_SLICE=16, CHUNK_BYTES=20,
       SPACING_MS=45, FAST_GUARD_MS=30, STALL_MS=100 };
/* A5 5B, low sequence byte, original flags, tick, signed fixed-point signals, CRC. */
typedef struct {
    uint8_t sync[2], seq, flags;
    uint32_t tick;
    int16_t pitch_cdeg, gx_ddeg_s, speed_mm_s;
    int8_t speed_pct, turn_pct, pwm_l, pwm_r;
    uint16_t crc;
} FastFrame;
typedef char check_fast[(sizeof(FastFrame)==CHUNK_BYTES && offsetof(FastFrame,crc)==18) ? 1 : -1];
static FastFrame brief;
static uint8_t fast, requested_fast;
typedef char check_chunks[(sizeof(TelemetryFrame)%CHUNK_BYTES==0) ? 1 : -1];
static uint16_t offset;
static TelemetryFrame frame;
static enum { IDLE, REQUEST, HAVE_MOTOR, COLLECT, PACK_MOTION, PACK_TARGETS, PACK_PWM, PACK_WHEELS, PACK_BAT, CHECKSUM, SENDING } state;
static uint32_t last_request, last_motor, last_control, started;
static uint16_t sequence, skipped, control_max, cursor, crc;
static uint8_t motor_max, dma_errors;
// 两次电机诊断帧之间的传感器累加值。每个控制周期 (5 ms) 记一次，发帧时取平均。
static float sum_gyro, sum_acc;
static uint16_t sum_count;

void App_Telemetry_SetFast(uint8_t mode)
{
    if (mode<=7) requested_fast=mode;
}

static const uint8_t *wire_data(void)
{
    return fast ? (const uint8_t *)&brief : (const uint8_t *)&frame;
}

void App_Telemetry_Init(void)
{
    RCC->AHBENR |= RCC_AHBENR_DMA1EN;
    (void)RCC->AHBENR;
    DMA1_Channel2->CCR = 0;
    DMA1->IFCR = DMA_IFCR_CGIF2;
    DMA1_Channel2->CPAR = (uint32_t)(uintptr_t)&USART3->DR;
    DMA1_Channel2->CCR = DMA_CCR1_DIR | DMA_CCR1_MINC;
    USART3->CR3 |= USART_CR3_DMAT;
    frame.sync[0]=0xA5; frame.sync[1]=0x5A; frame.version=1;
    brief.sync[0]=0xA5; brief.sync[1]=0x5B;
    fast=requested_fast=0;
    last_request=GetTick();
    state=IDLE;
}

TelemetryFrame *App_Telemetry_Motor(uint32_t now_ms)
{
    uint32_t gap = now_ms - last_motor;
    if (last_motor && gap > motor_max) motor_max = gap > 255 ? 255 : (uint8_t)gap;
    last_motor = now_ms;
    if (state != REQUEST && state != HAVE_MOTOR) return NULL;
    /* Refresh until the next control pass, preserving the setpoints actually used. */
    state=HAVE_MOTOR;
    return &frame;
}

TelemetryFrame *App_Telemetry_Control(uint32_t now_us)
{
    uint32_t gap = last_control ? now_us - last_control : 0;
    last_control = now_us;
    if (gap > 65535) gap=65535;
    if (gap > control_max) control_max=(uint16_t)gap;
    // 只读取已经算好的值，不影响控制。超过 1 秒没发帧就重新累加。
    if (sum_count>=200) { sum_gyro=sum_acc=0; sum_count=0; }
    sum_gyro+=App_MPU6050_GetGx();
    sum_acc+=App_MPU6050_GetAccelPitch();
    ++sum_count;
    if (state != HAVE_MOTOR) return NULL;
    frame.tick_ms = GetTick();
    frame.control_us=(uint16_t)gap;
    frame.control_max_us=control_max;
    frame.motor_max_ms=motor_max;
    frame.dma_errors=dma_errors;
    /* Short packets omit timing fields. Retain peaks until the next full snapshot. */
    if (!fast) { control_max=0; motor_max=0; }
    state=COLLECT;
    return &frame;
}

static int16_t quantize(float x,int16_t limit);
static void collect(void)
{
    /* All getters here are read-only. Never call the speed filters or I2C update. */
    // 旧回传格式中的 pitch 跟随实际反馈源，便于与控制目标对照。
    frame.pitch=Pitch_Read()->deg[Pitch_Read()->active]; frame.gx=App_MPU6050_GetGx();
    if (fast==0 || fast==2) {
        frame.ax=App_MPU6050_GetAx(); frame.ay=App_MPU6050_GetAy(); frame.az=App_MPU6050_GetAz();
    }
    if (!fast) {
        frame.gy=App_MPU6050_GetGy(); frame.gz=App_MPU6050_GetGz();
        frame.temp=App_MPU6050_GetTemperature();
        frame.roll=App_MPU6050_GetRoll(); frame.yaw=App_MPU6050_GetYaw();
        frame.pos_l=App_Encoder_Getpos_L(); frame.pos_r=App_Encoder_Getpos_R();
    }
    if (App_MPU6050_SampleValid()) frame.flags |= 2;
    if (GPIOA->ODR & GPIO_Pin_1) frame.flags |= 1;
    crc=0xffff; cursor=0;
    if (fast) {
        // 每五帧取一帧返送同一控制周期的实际指令和反馈，便于判断停车后是否还有积分残留。
        // A5 62：速度目标、速度反馈、速度误差积分、俯仰目标和实测角，单位 mm/s、mm、0.01°。
        if(fast==7 && frame.sequence%5==0){
            int16_t values[5];
            brief.sync[1]=0x62;brief.seq=(uint8_t)frame.sequence;brief.tick=frame.tick_ms;
            brief.flags=(frame.flags&3)|(Line_Read()->state<<4);
            values[0]=quantize(frame.speed_sp*1000,32767);
            values[1]=quantize(frame.speed*1000,32767);
            values[2]=quantize(frame.speed_sum*1000,32767);
            values[3]=quantize(frame.angle_sp*5729.57795f,32767);
            values[4]=quantize(frame.pitch*100,32767);
            memcpy((uint8_t *)&brief+8,values,10);
            state=CHECKSUM;return;
        }
        // A5 63：直线实验的电机和姿态诊断帧，用来查“给了速度指令却停着不动”。
        // 两轮平均的目标和实际转速（0.01 rad/s）；约 0.2 秒内的平均值：陀螺仪俯仰角速度
        // （0.01°/s）和加速度计算出的倾角（0.01°）；左右 PWM（百分比，有符号一字节）。
        if(fast==7 && frame.sequence%5==2){
            int16_t values[4];
            uint8_t *dst=(uint8_t *)&brief;
            brief.sync[1]=0x63;brief.seq=(uint8_t)frame.sequence;brief.tick=frame.tick_ms;
            brief.flags=(frame.flags&3)|(Line_Read()->state<<4);
            float n=sum_count?(float)sum_count:1.0f;
            values[0]=quantize((frame.target_l+frame.target_r)*50,32767);
            values[1]=quantize((frame.motor_l+frame.motor_r)*50,32767);
            values[2]=quantize(sum_gyro/n*100,32767);
            values[3]=quantize(sum_acc/n*100,32767);
            sum_gyro=sum_acc=0;sum_count=0;
            memcpy(dst+8,values,8);
            dst[16]=(uint8_t)quantize(frame.pwm_l,100);
            dst[17]=(uint8_t)quantize(frame.pwm_r,100);
            state=CHECKSUM;return;
        }
        // A5 60：绝对坐标按小端 float 米发送，航向为有符号百分之一度。
        // 低四位依次为电机、已定位、轮差被拒、曾有缺样。高四位为原点编号。
        if(fast==6 || fast==7){
            const Pose *q=Pose_Read();
            uint8_t *dst=(uint8_t *)&brief;
            int16_t angle=(int16_t)(q->yaw*100+(q->yaw<0?-.5f:.5f));
            brief.sync[1]=0x60;brief.seq=(uint8_t)frame.sequence;
            brief.flags=(frame.flags&1)|(q->ready<<1)|(q->rejected<<2)|(q->gap<<3)|(q->epoch<<4);
            brief.tick=q->ready?q->ms:frame.tick_ms;
            if(fast==7){
                // A5 61 复用位置帧头。X/Y 为毫米，距离为有符号毫米，状态放在配置高四位。
                const LineInfo *run=Line_Read();
                // 配置位 11 仅回传慢进提示，状态仍为行驶，保持心跳和人工接管。
                uint16_t cfg=run->config|(run->slow<<11)|((uint16_t)run->state<<12);
                int16_t x=quantize(q->x*1000,32767),y=quantize(q->y*1000,32767);
                brief.sync[1]=0x61;
                memcpy(dst+8,&x,2);memcpy(dst+10,&y,2);
                memcpy(dst+12,&run->mm,2);memcpy(dst+14,&cfg,2);
            }else{memcpy(dst+8,&q->x,4);memcpy(dst+12,&q->y,4);}
            memcpy(dst+16,&angle,2);
            state=CHECKSUM;return;
        }
        // 俯仰对比帧共 20 字节。前 8 字节为 A5 5F、序号、标志和车端毫秒时间戳。
        // 标志位 0 为电机，1 为采样有效，2 至 3 为反馈源，4 为预热完成，
        // 5 为明显降权，6 为 D 路补偿，7 为速度环、角度环或角速度环出现限幅。
        if (fast==5) {
            const PitchSnapshot *q=Pitch_Read();
            brief.sync[1]=0x5F; brief.seq=(uint8_t)frame.sequence; brief.tick=frame.tick_ms;
            brief.flags=(uint8_t)((frame.flags&3u)|(q->active<<2)|(q->ready<<4)|
                (q->adaptive<<5)|(q->compensated<<6)|((frame.flags&0x70u)?128u:0u));
            // 此模式暂借四个空闲字段保存同一周期的 A、B、C、D，分步打包时不再读取新角度。
            frame.ax=q->deg[0]; frame.ay=q->deg[1]; frame.az=q->deg[2]; frame.gy=q->deg[3];
            state=PACK_MOTION; return;
        }
        if (fast==4) {
            // 航向帧 A5 5E：序号、状态、车端毫秒数、Gz 原码累计值、
            // 左右轮累计计数低 16 位、上电零偏（0.001 度/秒）和 CRC。
            uint8_t *p=(uint8_t *)&brief;
            uint32_t z=App_MPU6050_YawSum();
            uint16_t l=App_Encoder_CountL(), r=App_Encoder_CountR();
            brief.sync[1]=0x5E;
            brief.seq=(uint8_t)frame.sequence;
            brief.flags=(frame.flags&3u)|App_MPU6050_YawFlags();
            brief.tick=frame.tick_ms;
            p[8]=(uint8_t)z; p[9]=(uint8_t)(z>>8); p[10]=(uint8_t)(z>>16); p[11]=(uint8_t)(z>>24);
            p[12]=(uint8_t)l; p[13]=(uint8_t)(l>>8); p[14]=(uint8_t)r; p[15]=(uint8_t)(r>>8);
            state=PACK_MOTION;
            return;
        }
        brief.sync[1]=fast==3 ? 0x5D : fast==2 ? 0x5C : 0x5B;
        brief.seq=(uint8_t)frame.sequence; brief.flags=frame.flags; brief.tick=frame.tick_ms;
        state=PACK_MOTION;
    } else state=CHECKSUM;
}

/* Only used in the last task. Invalid samples use the reserved negative minimum. */
static int16_t quantize(float x, int16_t limit)
{
    if (x!=x) return limit==100 ? -128 : -32768;
    if (x>=limit) return limit;
    if (x<=-limit) return -limit;
    return (int16_t)(x+(x<0 ? -0.5f : 0.5f));
}

/* Offset binary, code zero reserved for invalid/out-of-range. */
static uint16_t wheel_code(float v, int16_t mid)
{
    if (!(v > -mid+0.5f && v < mid-0.5f)) return 0;
    return (uint16_t)(quantize(v,mid-1)+mid);
}

static void start_chunk(uint32_t now)
{
    started=now;
    DMA1->IFCR=DMA_IFCR_CGIF2;
    DMA1_Channel2->CMAR=(uint32_t)(uintptr_t)(wire_data()+offset);
    DMA1_Channel2->CNDTR=CHUNK_BYTES;
    __DMB();
    DMA1_Channel2->CCR |= DMA_CCR1_EN;
    state=SENDING;
}

/* CRC-16/CCITT-FALSE. At most 16 data bytes per pass, two nibbles per byte. */
static void checksum_slice(void)
{
    static const uint16_t lut[16]={
        0x0000,0x1021,0x2042,0x3063,0x4084,0x50a5,0x60c6,0x70e7,
        0x8108,0x9129,0xa14a,0xb16b,0xc18c,0xd1ad,0xe1ce,0xf1ef
    };
    const uint8_t *data=wire_data();
    uint16_t length=fast ? offsetof(FastFrame,crc) : offsetof(TelemetryFrame,crc);
    uint16_t end=cursor+CRC_SLICE;
    if (end>length) end=length;
    for (; cursor<end; ++cursor) {
        crc ^= (uint16_t)data[cursor] << 8;
        crc=(uint16_t)((crc<<4)^lut[crc>>12]);
        crc=(uint16_t)((crc<<4)^lut[crc>>12]);
    }
    if (cursor!=length) return;
    if (fast) brief.crc=crc;
    else frame.crc=crc;
    offset=0;
    start_chunk(GetTick());
}

void App_Telemetry_Proc(void)
{
    /* Last task of the cooperative scheduler. No polling loops or retries. */
    uint32_t now;
    if (state==COLLECT) { collect(); return; }
    // 第 8 至 17 字节依次放 A、B、C、D 和目标角，各占两个字节，单位为 0.01 度。
    // 复用短帧存储空间，成员名来自原高速模式。停机时目标用 0x8000 标记无效。
    // 最后两个字节保存 CRC 校验值。
    if (fast==5 && state==PACK_MOTION) {
        brief.pitch_cdeg=quantize(frame.ax*100.0f,32767);
        brief.gx_ddeg_s=quantize(frame.ay*100.0f,32767);
        brief.speed_mm_s=quantize(frame.az*100.0f,32767);
        state=PACK_TARGETS; return;
    }
    if (fast==5 && state==PACK_TARGETS) {
        uint8_t *p=(uint8_t *)&brief;
        uint16_t d=(uint16_t)quantize(frame.gy*100.0f,32767);
        uint16_t sp=(brief.flags&1u)?(uint16_t)quantize(frame.angle_sp*5729.57795f,32767):0x8000u;
        p[14]=(uint8_t)d; p[15]=(uint8_t)(d>>8);
        p[16]=(uint8_t)sp; p[17]=(uint8_t)(sp>>8);
        state=CHECKSUM; return;
    }
    if (fast==4 && state==PACK_MOTION) {
        uint8_t *p=(uint8_t *)&brief;
        float v=App_MPU6050_YawOffset()*1000.0f;
        uint16_t b=(v>=-32767 && v<=32767) ? (uint16_t)quantize(v,32767) : 0x8000u;
        p[16]=(uint8_t)b; p[17]=(uint8_t)(b>>8);
        state=CHECKSUM; return;
    }
    /* A5 5D. Same control snapshot: measured/target centidegrees,
       unsigned offset codes for speed setpoint (11 bits), feedback (13),
       and L/R wheel rates (12 each). Zero code denotes unavailable. */
    if (fast==3 && state==PACK_MOTION) {
        uint8_t *p=(uint8_t *)&brief;
        uint16_t actual=(uint16_t)quantize(frame.pitch*100.0f,32767);
        uint16_t target=(frame.flags&1) ?
            (uint16_t)quantize(frame.angle_sp*5729.57795f,32767) : 0x8000u;
        p[8]=(uint8_t)actual; p[9]=(uint8_t)(actual>>8);
        p[10]=(uint8_t)target; p[11]=(uint8_t)(target>>8);
        state=PACK_TARGETS; return;
    }
    if (fast==3 && state==PACK_TARGETS) {
        uint8_t *p=(uint8_t *)&brief;
        uint32_t v=wheel_code(frame.speed_sp*1000,1024) |
            ((uint32_t)wheel_code(frame.speed*1000,4096)<<11);
        p[12]=(uint8_t)v; p[13]=(uint8_t)(v>>8); p[14]=(uint8_t)(v>>16);
        state=PACK_WHEELS; return;
    }
    if (fast==3 && state==PACK_WHEELS) {
        uint8_t *p=(uint8_t *)&brief;
        uint32_t w=wheel_code(frame.control_l*20,2048) |
            ((uint32_t)wheel_code(frame.control_r*20,2048)<<12);
        p[15]=(uint8_t)w; p[16]=(uint8_t)(w>>8); p[17]=(uint8_t)(w>>16);
        state=CHECKSUM; return;
    }
    /* A5 5C payload: 3x10-bit g, 2x13-bit rad/s, 8-bit V, two signed PWM. */
    if (fast==2 && state==PACK_MOTION) {
        uint8_t *p=(uint8_t *)&brief;
        uint32_t a=wheel_code(frame.ax*200,512) |
            ((uint32_t)wheel_code(frame.ay*200,512)<<10) |
            ((uint32_t)wheel_code(frame.az*200,512)<<20);
        p[8]=(uint8_t)a; p[9]=(uint8_t)(a>>8);
        p[10]=(uint8_t)(a>>16); p[11]=(uint8_t)(a>>24);
        state=PACK_WHEELS; return;
    }
    if (state==PACK_WHEELS) {
        uint8_t *p=(uint8_t *)&brief;
        uint32_t w=wheel_code(frame.motor_l*40,4096) |
            ((uint32_t)wheel_code(frame.motor_r*40,4096)<<13);
        p[11]|=(uint8_t)(w<<6); p[12]=(uint8_t)(w>>2);
        p[13]=(uint8_t)(w>>10); p[14]=(uint8_t)(w>>18);
        state=PACK_BAT; return;
    }
    if (state==PACK_BAT) {
        ((uint8_t *)&brief)[15]=(frame.battery>=0 && frame.battery<=10.16f) ?
            (uint8_t)quantize(frame.battery*25,254) : 255;
        state=PACK_PWM; return;
    }
    if (state==PACK_MOTION) {
        brief.pitch_cdeg=quantize(frame.pitch*100.0f,32767);
        brief.gx_ddeg_s=quantize(frame.gx*10.0f,32767);
        state=PACK_TARGETS; return;
    }
    if (state==PACK_TARGETS) {
        brief.speed_mm_s=quantize(frame.speed*1000.0f,32767);
        brief.speed_pct=(int8_t)quantize(frame.speed_sp*(100.0f/0.7f),100);
        brief.turn_pct=(int8_t)quantize(frame.turn_sp*(100.0f/15.0f),100);
        state=PACK_PWM; return;
    }
    if (state==PACK_PWM) {
        brief.pwm_l=(int8_t)quantize(frame.pwm_l,100);
        brief.pwm_r=(int8_t)quantize(frame.pwm_r,100);
        state=CHECKSUM; return;
    }
    if (state==CHECKSUM) { checksum_slice(); return; }
    now=GetTick();
    if (state==SENDING && now-started>=(fast ? FAST_GUARD_MS : SPACING_MS)) {
        uint32_t flags=DMA1->ISR;
        if ((flags & (DMA_ISR_TEIF2 | DMA_ISR_TCIF2)) || now-started>=STALL_MS) {
            DMA1_Channel2->CCR &= ~DMA_CCR1_EN;
            DMA1->IFCR=DMA_IFCR_CGIF2;
            if ((flags & DMA_ISR_TEIF2) || !(flags & DMA_ISR_TCIF2)) {
                ++dma_errors;
                state=IDLE;
            } else {
                offset+=CHUNK_BYTES;
                if (!fast && offset<sizeof(frame)) start_chunk(now);
                else state=IDLE;
            }
        }
    }
    if (state==IDLE && requested_fast!=fast) {
        fast=requested_fast;
        last_request=now-(fast ? FAST_MS : PERIOD_MS);
    }
    uint32_t period=fast ? FAST_MS : PERIOD_MS;
    if ((uint32_t)(now-last_request)<period) return;
    uint32_t periods=(now-last_request)/period;
    last_request+=periods*period;
    sequence+=(uint16_t)periods;
    skipped+=(uint16_t)(periods-1);
    if (state!=IDLE || (DMA1_Channel2->CCR & DMA_CCR1_EN)) { ++skipped; return; }
    frame.flags=0;
    frame.sequence=sequence;
    frame.skipped=skipped;
    state=REQUEST;
}
