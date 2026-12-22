#ifndef APP_ENCODER_H
#define APP_ENCODER_H

#include "stm32f10x.h"

void App_Encoder_Init(void);
// 供航向回传使用，单位为脉冲计数，无需再次读取轮速。
uint16_t App_Encoder_CountL(void);
uint16_t App_Encoder_CountR(void);
float App_Encoder_Getpos_L(void);
float App_Encoder_Getpos_R(void);
float App_Encoder_GetSpeed_L(void);
float App_Encoder_GetSpeed_R(void);

#endif
