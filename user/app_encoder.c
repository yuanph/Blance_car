#include "app_encoder.h"
#include "delay.h"
#include "math.h"

// 某些厂商的中断编号命名为 EXTI10_15_IRQn
#ifndef EXTI15_10_IRQn
#ifdef EXTI10_15_IRQn
#define EXTI15_10_IRQn EXTI10_15_IRQn
#else
#define EXTI15_10_IRQn 40
#endif
#endif

// 使用encoder变量记录左右电机的角度
static volatile float encoder_l = 0;
static volatile float encoder_r = 0;

// 使用direction变量记录左右电机的旋转方向，1为正转，-1为反转 +2 表示从反转到正转，-2表示从正转到反转
// 左右电机旋转的方向
static volatile int8_t direction_l = 1;
static volatile int8_t direction_r = 1;
// 左右电机 t0与t1用来记录T法测速的时间间隔 t2记录上上一个边沿
static volatile uint64_t t0_l = 0;
static volatile uint64_t t1_l = 0;
static volatile uint64_t t2_l = 0;


static volatile uint64_t t0_r = 0;
static volatile uint64_t t1_r = 0;
static volatile uint64_t t2_r = 0;

// 一阶低通滤波系数（1ms 采样周期下 0.25 对应约 3ms 时间常数，兼顾平滑与响应速度；越小越平滑但滞后略增）
#define ENCODER_SPEED_LPF_ALPHA 0.5f

static float speed_l_filtered = 0.0f;
static float speed_r_filtered = 0.0f;

// 左编码器的初始化
static void Encoder_L_Init(void);
// 右编码器的初始化
static void Encoder_R_Init(void);

// 初始化编码器模块
void App_Encoder_Init(void)
{
    // 左编码器初始化
    Encoder_L_Init();
    // 右编码器初始化
    Encoder_R_Init();
}
// 航向模式只读左右编码器累计脉冲的低 16 位。负计数先转有符号整数，再取低位。
uint16_t App_Encoder_CountL(void) { return (uint16_t)(int32_t)encoder_l; }
uint16_t App_Encoder_CountR(void) { return (uint16_t)(int32_t)encoder_r; }
// 获取左编码器累计转角，单位为度。
float App_Encoder_Getpos_L(void)
{
    return encoder_l / 22.0f / (30613.0f / 1500.0f) * 360.0f;
}
// 获取右编码器的角度
float App_Encoder_Getpos_R(void)
{
    return encoder_r / 22.0f / (30613.0f / 1500.0f) * 360.0f;
}
// 获取左编码器的速度
float App_Encoder_GetSpeed_L(void)
{
    __disable_irq();
    int8_t direction_copy = direction_l;
    uint64_t t0_copy = t0_l;
    uint64_t t2_copy = t2_l;
    __enable_irq();

    if ((direction_copy != 1 && direction_copy != -1) || t2_copy == 0)
    {
        speed_l_filtered = 0.0f;
        return 0.0f; // 如果方向不为1或-1，或尚未收到完整周期，返回速度为0
    }

    uint64_t now = GetUs();
    uint64_t dt_pulse = (t0_copy >= t2_copy) ? (t0_copy - t2_copy) : 0;
    uint64_t dt_idle = (now >= t0_copy) ? ((now - t0_copy) * 2) : 0;
    uint64_t dt = (dt_pulse >= dt_idle) ? dt_pulse : dt_idle;
    if (dt == 0)
    {
        return speed_l_filtered;
    }

    float raw_speed = (float)(direction_copy * 2) / ((float)dt * 1e-6f) / 22.0f / (30613.0f / 1500.0f) * 360.0f *0.01745f;
    speed_l_filtered = ENCODER_SPEED_LPF_ALPHA * raw_speed + (1.0f - ENCODER_SPEED_LPF_ALPHA) * speed_l_filtered;
    return speed_l_filtered;
}
// 获取右编码器的速度
float App_Encoder_GetSpeed_R(void)
{
    __disable_irq();
    int8_t direction_copy = direction_r;
    uint64_t t0_copy = t0_r;
    uint64_t t2_copy = t2_r;
    __enable_irq();

    if ((direction_copy != 1 && direction_copy != -1) || t2_copy == 0)
    {
        speed_r_filtered = 0.0f;
        return 0.0f; // 如果方向不为1或-1，或尚未收到完整周期，返回速度为0
    }

    uint64_t now = GetUs();
    uint64_t dt_pulse = (t0_copy >= t2_copy) ? (t0_copy - t2_copy) : 0;
    uint64_t dt_idle = (now >= t0_copy) ? ((now - t0_copy) * 2) : 0;
    uint64_t dt = (dt_pulse >= dt_idle) ? dt_pulse : dt_idle;
    if (dt == 0)
    {
        return speed_r_filtered;
    }

    float raw_speed = (float)(direction_copy * 2) / ((float)dt * 1e-6f) / 22.0f / (30613.0f / 1500.0f) * 360.0f *0.01745f;
    speed_r_filtered = ENCODER_SPEED_LPF_ALPHA * raw_speed + (1.0f - ENCODER_SPEED_LPF_ALPHA) * speed_r_filtered;
    return speed_r_filtered;
}

// 左编码器的初始化
// gpio 左编码器 ENCB PB15 ENCA PB14 IPU
static void Encoder_L_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    // EXTI 初始化
    // 让EXTI_LINE3监控PB14引脚
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource14);
    EXTI_InitTypeDef EXTI_InitStructure = {0};
    EXTI_InitStructure.EXTI_Line = EXTI_Line14;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
    EXTI_Init(&EXTI_InitStructure);

    // 开启EXTI 中断
    NVIC_InitTypeDef NVIC_InitStructure = {0};
    NVIC_InitStructure.NVIC_IRQChannel = EXTI15_10_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_Init(&NVIC_InitStructure);
}
// 右编码器的初始化
// gpio 右编码器 ENCB PB4 ENCA PB3 IPU
// 010 SWJ
static void Encoder_R_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3 | GPIO_Pin_4;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
    // EXTI 初始化
    // 让EXTI_LINE3监控PB3引脚
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource3);
    EXTI_InitTypeDef EXTI_InitStructure = {0};
    EXTI_InitStructure.EXTI_Line = EXTI_Line3;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
    EXTI_Init(&EXTI_InitStructure);
    // 开启EXTI 中断
    NVIC_InitTypeDef NVIC_InitStructure = {0};
    NVIC_InitStructure.NVIC_IRQChannel = EXTI3_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_Init(&NVIC_InitStructure);
}

// 右 EXTI3 中断服务函数
void EXTI3_IRQHandler(void)
{
    EXTI_ClearFlag(EXTI_Line3);

    t2_r = t1_r;
    t1_r = t0_r;
    t0_r = GetUs();

    uint8_t a = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_3);
    uint8_t b = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_4);
    if (((a == Bit_SET) &&(b == Bit_RESET)) || ((a == Bit_RESET) && (b == Bit_SET)))
    {
        encoder_r++;
        if (direction_r < 0)
        {
            direction_r = 2; //表示从反转到正转
        }
        else
        {
            direction_r = 1; 
        }
    }
    else
    {
        encoder_r--;
        if (direction_r > 0)
        {
            direction_r = -2; //表示从正转到反转
        }
        else
        {
            direction_r = -1; 
        }
    }
}
// 左 EXTI15_10 中断服务函数
void EXTI15_10_IRQHandler(void)
{
    if (EXTI_GetFlagStatus(EXTI_Line14) != SET)
    {
        return;
    }
    EXTI_ClearFlag(EXTI_Line14);
    t2_l = t1_l;
    t1_l = t0_l;
    t0_l = GetUs();
    uint8_t a = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_14);
    uint8_t b = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_15);

    // 反转电机转速方向，与右电机对齐
    if (((a == Bit_SET) && (b == Bit_RESET)) || ((a == Bit_RESET) && (b == Bit_SET)))
    {
        encoder_l--;

        if (direction_l > 0) //之前轮胎正转
        {
            direction_l = -2; //表示从正转到反转
        }
        else
        {
            direction_l = -1; 
        }
    }
    else
    {
        encoder_l++;
        if (direction_l < 0)
        {
            direction_l = 2; //表示从反转到正转
        }
        else
        {
            direction_l = 1; 
        }
    }

}
