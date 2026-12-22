#include "stm32f10x.h"
#include "app_bat.h"
#include "app_button.h"
#include "app_pwm.h"
#include "../test/my_mpu6050_test.h"
#include "app_encoder.h"
#include "app_motor.h"
#include "delay.h"
#include "usart.h"
#include "app_usart2.h"
#include "task.h"
#include "pid.h"
#include "app_mpu6050.h"
#include "app_control.h"
#include "app_rc.h"
#include "app_telemetry.h"


int main(void)
{
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	NVIC_SetPriority(SysTick_IRQn, 0);
	// mpu6050_EularAngleTest();
	// mpu6050_test();
	// Encoder_T_Method_Test();
	// Encoder_M_Method_Test();
	// Encoder_Test();
	// Bat_test();
	// PWM_Test();

	app_button_init();
	App_Encoder_Init();
	App_PWM_Init();
	App_bat_Init();
	App_Motor_Init();
	// App_USART2_Init();
	App_MPU6050_Init();
	App_Control_Init();
	App_Rc_init();
	App_Telemetry_Init();

	
	while(1)
	{
		app_button_Proc();
		App_bat_Proc();
		App_Motor_Proc();
		App_MPU6050_Proc();
		App_Control_Proc();
		App_Rc_proc();

		App_Telemetry_Proc();
	}
}

