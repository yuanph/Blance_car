#ifndef APP_MOTOR_H
#define APP_MOTOR_H

#include "stm32f10x.h"

void App_Motor_Init(void);
void App_Motor_Proc(void);
void App_Motor_SetSpeeds(float left, float right);
uint8_t App_Motor_IsRequested(void);
void App_Motor_Cmd(uint8_t On);
enum { MOTOR_TRIP_ANGLE = 1, MOTOR_TRIP_LIMIT = 2 };
void App_Motor_Trip(uint8_t cause);

#endif
