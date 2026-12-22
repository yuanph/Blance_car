#include "mpu6050_test.h"
#include "app_usart2.h"
#include "app_mpu6050.h"
#include "usart.h"
#include "delay.h"
#include "task.h"


void mpu6050_test(void)
{
    App_USART2_Init();
    App_MPU6050_Init();
    while (1)
    {
        App_MPU6050_Update();
        float ax = App_MPU6050_GetAx();
        float ay = App_MPU6050_GetAy();
        float az = App_MPU6050_GetAz();
        float temperature = App_MPU6050_GetTemperature();
        float gx = App_MPU6050_GetGx();
        float gy = App_MPU6050_GetGy();
        float gz = App_MPU6050_GetGz();
        My_USART_Printf(USART2,"%.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f\n", ax, ay, az, temperature, gx, gy, gz);    
        Delay(10);
    }
}

static void usart2_proc(void)
{
    PERIODIC(10);// 进程函数5ms执行一次
    My_USART_Printf(USART2,"%.2f, %.2f, %.2f\n", App_MPU6050_GetYaw(), App_MPU6050_GetPitch(), App_MPU6050_GetRoll());
}

// 测试陀螺仪 转换成 欧拉角
void mpu6050_EularAngleTest(void)
{
    App_MPU6050_Init();
    App_USART2_Init();
    while (1)
    {
        App_MPU6050_Proc();
        usart2_proc();
    }
}

