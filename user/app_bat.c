#include "app_bat.h"
#include "stm32f10x.h"
#include "delay.h"
static volatile float voltage_bat; // 电池电压
static void TIM2_TRGO_Inint(void);
static void ADC1_Init(void);
static void Led_Init(void);

// 对电压检查模块进行初始化
void App_bat_Init(void)
{
    TIM2_TRGO_Inint();
    ADC1_Init();
    Led_Init();
}

static uint32_t lastTime = 0; // 上次led切换的时间
static uint8_t stage = 0;     // led当前的状态 0 表示熄灭 1表示点亮

//
// 电池电压任务监控模块 任务切片
void App_bat_Proc(void)
{
    // 满电需要点亮3个led
    if (voltage_bat > 7.9)
    {
        GPIO_WriteBit(GPIOA, GPIO_Pin_4, Bit_SET);
        GPIO_WriteBit(GPIOA, GPIO_Pin_5, Bit_SET);
        GPIO_WriteBit(GPIOA, GPIO_Pin_6, Bit_SET);
    }
    // 75%的点亮2个led
    else if (voltage_bat > 7.4)
    {
        GPIO_WriteBit(GPIOA, GPIO_Pin_4, Bit_SET);
        GPIO_WriteBit(GPIOA, GPIO_Pin_5, Bit_SET);
        GPIO_WriteBit(GPIOA, GPIO_Pin_6, Bit_RESET);
    }
    // 50%的点亮1个led
    else if (voltage_bat > 7.0)
    {
        GPIO_WriteBit(GPIOA, GPIO_Pin_4, Bit_SET);
        GPIO_WriteBit(GPIOA, GPIO_Pin_5, Bit_RESET);
        GPIO_WriteBit(GPIOA, GPIO_Pin_6, Bit_RESET);
    }
    // 25%的点亮0个led
    else if (voltage_bat > 6.5)
    {
        GPIO_WriteBit(GPIOA, GPIO_Pin_4, Bit_RESET);
        GPIO_WriteBit(GPIOA, GPIO_Pin_5, Bit_RESET);
        GPIO_WriteBit(GPIOA, GPIO_Pin_6, Bit_RESET);
    }
    else
    {
        uint32_t now = GetTick();
        if (now - lastTime > 100)
        {
            switch (stage)
            {
            case 0: // 当前熄灭，点亮led
                GPIO_WriteBit(GPIOA, GPIO_Pin_4, Bit_SET);
                GPIO_WriteBit(GPIOA, GPIO_Pin_5, Bit_SET);
                GPIO_WriteBit(GPIOA, GPIO_Pin_6, Bit_SET);
                stage = 1;
                break;

            case 1: // 当前点亮，熄灭led
                GPIO_WriteBit(GPIOA, GPIO_Pin_4, Bit_RESET);
                GPIO_WriteBit(GPIOA, GPIO_Pin_5, Bit_RESET);
                GPIO_WriteBit(GPIOA, GPIO_Pin_6, Bit_RESET);
                stage = 0;
                break;
            default:
                break;
            }
            lastTime = now;
        }
    }
}

// 指示灯led初始化 out_pp PA4 PA5 PA6
static void Led_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
}

// 获取电池的当前电压
float App_bat_Get(void)
{
    return voltage_bat;
}

// 中断相应函数
void ADC1_2_IRQHandler(void)
{
    if (ADC_GetFlagStatus(ADC1, ADC_FLAG_JEOC) == SET)
    {
        ADC_ClearFlag(ADC1, ADC_FLAG_JEOC);
        // 获取ADC值
        uint16_t adc_value = ADC_GetInjectedConversionValue(ADC1, ADC_InjectedChannel_1);
        // 计算电压
        float voltage = (float)adc_value / 4095.0f;
        voltage_bat = voltage * 8.4f;
    }
}
// 配置TIM1 TRGO
static void TIM2_TRGO_Inint(void)
{
    // 1.初始化TIM2以及配置
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructInit = {0};
    TIM_TimeBaseStructInit.TIM_Prescaler = 72 - 1;
    TIM_TimeBaseStructInit.TIM_Period = 1000 - 1;
    TIM_TimeBaseStructInit.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseStructInit.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM2, &TIM_TimeBaseStructInit);
    // 1.2初始化从模式控制器
    TIM_SelectOutputTrigger(TIM2, TIM_TRGOSource_Update);
    // 闭合时基单元
    TIM_Cmd(TIM2, ENABLE);
}
// 配置ADC
static void ADC1_Init(void)
{
    // 2.初始化ADC
    // 2.1设置ADC分频器 f = 12MHZ
    RCC_ADCCLKConfig(RCC_PCLK2_Div6);
    // 2.2初始化IO引脚 PB0
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    // 2.3初始化ADC
    // 2.3.1开启ADC时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_ADC1, ENABLE);
    // 2.3.2初始化ADC
    // 常规序列的配置
    ADC_InitTypeDef ADC_InitStructure = {0};
    ADC_InitStructure.ADC_Mode = ADC_Mode_Independent;
    ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;
    ADC_InitStructure.ADC_DataAlign = ADC_DataAlign_Right;
    ADC_InitStructure.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None;
    ADC_InitStructure.ADC_NbrOfChannel = 1;
    ADC_InitStructure.ADC_ScanConvMode = DISABLE;
    ADC_Init(ADC1, &ADC_InitStructure);
    // 配置注入序列
    ADC_ExternalTrigInjectedConvConfig(ADC1, ADC_ExternalTrigInjecConv_T2_TRGO);
    ADC_ExternalTrigInjectedConvCmd(ADC1, ENABLE);
    // 配置注入通道
    ADC_InjectedChannelConfig(ADC1, ADC_Channel_8, 1, ADC_SampleTime_1Cycles5);
    // 2.3.3配置JEOC中断
    ADC_ITConfig(ADC1, ADC_IT_JEOC, ENABLE);
    // 配置NVIC
    NVIC_InitTypeDef NVIC_InitStructure = {0};
    NVIC_InitStructure.NVIC_IRQChannel = ADC1_2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
    NVIC_Init(&NVIC_InitStructure);

    // 2.3.4开启ADC总开关
    ADC_Cmd(ADC1, ENABLE);
}
