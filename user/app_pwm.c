#include "app_pwm.h"
static void STBY_Pin_Init(void);
static void Motor_L_Init(void); // 左电机初始化
static void Motor_R_Init(void); // 右电机初始化
// 对TB6612进行初始化
void App_PWM_Init(void)
{
    STBY_Pin_Init(); // 初始化STBY引脚
    Motor_L_Init();  // 左电机初始化
    Motor_R_Init();  // 右电机初始化
}
// 控制TB6612的使能STBY引脚
// 控制其使能或者否
void App_PWM_Cmd(uint8_t on)
{
    if (on == 1)
    {
        GPIO_WriteBit(GPIOA, GPIO_Pin_1, Bit_SET);
    }
    else
    {
        GPIO_WriteBit(GPIOA, GPIO_Pin_1, Bit_RESET);
    }
}
#include "math.h"
// 设置左右电机 Duty的值
// duty 范围 -100.0f ~ 100.0f
void App_PWM_Set_L(float duty)
{
    float sign; // 符号，正数 -+1，负数 --1

    if (duty >= 0)
    {
        sign = 1;
    }
    else
    {
        sign = -1;
    }

    duty = fabsf(duty);
    // 正转 AIN1 AIN2
    if (sign < 0) //反转
    {
        GPIO_WriteBit(GPIOA, GPIO_Pin_9, Bit_SET);
        GPIO_WriteBit(GPIOA, GPIO_Pin_10, Bit_RESET);
    }
    // 负转
    else
    {
        GPIO_WriteBit(GPIOA, GPIO_Pin_9, Bit_RESET);
        GPIO_WriteBit(GPIOA, GPIO_Pin_10, Bit_SET);
    }

    uint16_t CCR = duty / 100.0f * 1000;
    TIM_SetCompare1(TIM1, CCR);
}
void App_PWM_Set_R(float duty)
{
    float sign; // 符号，正数 -+1，负数 --1
    if (duty >= 0)
    {
        sign = 1;
    }
    else
    {
        sign = -1;
    }

    duty = fabsf(duty);
    // 正转 AIN1 AIN2
    if (sign > 0)
    {
        GPIO_WriteBit(GPIOB, GPIO_Pin_5, Bit_SET);
        GPIO_WriteBit(GPIOB, GPIO_Pin_7, Bit_RESET);
    }
    // 负转
    else
    {
        GPIO_WriteBit(GPIOB, GPIO_Pin_5, Bit_RESET);
        GPIO_WriteBit(GPIOB, GPIO_Pin_7, Bit_SET);
    }

    uint16_t CCR = duty / 100.0f * 1000;
    TIM_SetCompare1(TIM4, CCR);
}

// 初始化STBY引脚
// PA1 OUT-PP
static void STBY_Pin_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
}
// 左电机初始化
//  AIN1 PA9 OUT-PP
//  AIN2 PA10 OUT-PP

static void Motor_L_Init(void)
{
    // 初始化AIN1 与 AIN2
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9 | GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // 初始化PWM
    // 初始化PA8 AF-PP
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    // 初始化TIM1
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);
    // TIM1 Configuration
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure = {0};
    TIM_TimeBaseStructure.TIM_Period = 999;  // 1000 - 1
    TIM_TimeBaseStructure.TIM_Prescaler = 1; // 72 - 1
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM1, &TIM_TimeBaseStructure);
    // 闭合时基单元开关
    TIM_Cmd(TIM1, ENABLE);

    // TIM1 Channel 1 PWM Mode configuration
    TIM_OCInitTypeDef TIM_OCInitStructure = {0};
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = 0;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OC1Init(TIM1, &TIM_OCInitStructure);
    // MOE Main Output Enable
    TIM_CtrlPWMOutputs(TIM1, ENABLE);
}

// 右电机初始化
// BIN1 PB5 OUT-PP
// BIN2 PB7 OUT-PP

static void Motor_R_Init(void)
{
    // 初始化BIN1 与 BIN2
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    // 初始化PB6 AF-PP
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    // TIM4 Configuration
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure = {0};
    TIM_TimeBaseStructure.TIM_Period = 999;  // 1000 - 1
    TIM_TimeBaseStructure.TIM_Prescaler = 1; // 72 - 1
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM4, &TIM_TimeBaseStructure);
    // 闭合时基单元开关
    TIM_Cmd(TIM4, ENABLE);

    // TIM4 Channel 1 PWM Mode configuration
    TIM_OCInitTypeDef TIM_OCInitStructure = {0};
    TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
    TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
    TIM_OCInitStructure.TIM_Pulse = 0;
    TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OC1Init(TIM4, &TIM_OCInitStructure);
    // MOE Main Output Enable
    TIM_CtrlPWMOutputs(TIM4, ENABLE);
}
