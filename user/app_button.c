#include "app_button.h"
#include "button.h"
#include "app_motor.h"
#include "app_control.h"

static Button_TypeDef userKey;
static void OnUserKey_Clicked(uint8_t clicks);
// 按钮初始化
void app_button_init(void)
{

    Button_InitTypeDef button_initstruct = {0};
    button_initstruct.GPIOx = GPIOA;
    button_initstruct.GPIO_Pin = GPIO_Pin_11;
    button_initstruct.button_clicked_cb = OnUserKey_Clicked;
    My_Button_Init(&userKey,&button_initstruct);
    
}
void app_button_Proc(void)
{
    My_Button_Proc(&userKey);
}
// 单击切换。先断开驱动，再复位平衡环，等待下一次控制计算。
static void OnUserKey_Clicked(uint8_t clicks)
{
    if (clicks == 1)
    {
        App_Motor_Cmd(!App_Motor_IsRequested());
        App_Control_Reset();
    }
}
