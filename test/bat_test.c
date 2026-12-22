#include "bat_test.h"
#include "stm32f10x.h"
#include "usart.h"
#include "app_usart2.h"
#include "app_bat.h"
#include "delay.h"
// 电池监控模块测试
// 通过串口2将电压发送给电脑

void Bat_test(void)
{
    // 初始化串口2
    App_USART2_Init();
    // 初始化电池监控模块
    App_bat_Init();

    while (1)
    {
        // 读取电池电压
        float voltage = App_bat_Get();

        My_USART_Printf(USART2, "%.3f\n", voltage);
        // 每间隔10ms读取一次电压
        Delay(10);
    }

}
