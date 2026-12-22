#ifndef APP_BAT_H
#define APP_BAT_H

#include "stm32f10x.h"
void App_bat_Init(void);
float App_bat_Get(void);
void App_bat_Proc(void);

#endif //防止头文件被重引用
