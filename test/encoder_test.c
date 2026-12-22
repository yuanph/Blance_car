#include "encoder_test.h"
#include "app_usart2.h"
#include "delay.h"
#include "app_encoder.h"
// 对编码器的位置信号进行测试
// 通过调试用的串口把编码器的当前的位置发送到电脑上
// 

void Encoder_Test(void)
{
    App_USART2_Init();
    App_Encoder_Init();
    while(1)
    {
        float pos_l = App_Encoder_Getpos_L();
        float pos_r = App_Encoder_Getpos_R();
        My_USART_Printf(USART2,"%f, %f\n",pos_l,pos_r);
        Delay(50);
    }

}
static float last_pos_l = 0;
static float last_pos_r = 0;
// 对M法进行测试
void Encoder_M_Method_Test(void)
{
    App_Encoder_Init();
    App_USART2_Init();

    while (1)
    {
        Delay(1);
        float pos_l = App_Encoder_Getpos_L();
        float pos_r = App_Encoder_Getpos_R();
        float M_l = (pos_l - last_pos_l);
        float M_r = (pos_r - last_pos_r);

        float w_l = M_l / 0.001f;
        float w_r = M_r / 0.001f;
        My_USART_Printf(USART2,"%f, %f,%f,%f\n", w_l, w_r, pos_l, pos_r);
        last_pos_l = pos_l;
        last_pos_r = pos_r;
    }

}
// T法测速测试
void Encoder_T_Method_Test(void)
{   
    App_Encoder_Init();
    App_USART2_Init();

    while (1)
    {
        Delay(1);
        float w_l = App_Encoder_GetSpeed_L();
        float w_r = App_Encoder_GetSpeed_R();
        My_USART_Printf(USART2,"%f, %f\n", w_l, w_r);
    }

} 
