#ifndef app_mpu6050_h
#define app_mpu6050_h

#include "stm32f10x.h"

// mpu6050进行初始化
void App_MPU6050_Init(void);
void App_MPU6050_Proc(void);
void App_MPU6050_Update(void);
uint8_t App_MPU6050_SampleValid(void);
float App_MPU6050_GetAx(void);
float App_MPU6050_GetAy(void);
float App_MPU6050_GetAz(void);
float App_MPU6050_GetTemperature(void);
float App_MPU6050_GetGx(void);
float App_MPU6050_GetGy(void);
float App_MPU6050_GetGz(void);
// 航向实验读取原码累计值、校准状态和上电零偏（度/秒）。
uint32_t App_MPU6050_YawSum(void);
uint8_t App_MPU6050_YawFlags(void);
float App_MPU6050_YawOffset(void);
float App_MPU6050_GetYaw(void);
// GetPitch 返回 A 路互补角，GetAccelPitch 返回融合前的加速度倾角，单位为度。
float App_MPU6050_GetPitch(void);
float App_MPU6050_GetAccelPitch(void);
float App_MPU6050_GetRoll(void);

#endif
