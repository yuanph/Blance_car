#include "app_mpu6050.h"
#include "i2c.h"
#include "delay.h"
#include "task.h"
#include "math.h"
#include "qmath.h"
#include "app_motor.h"

static float ax, ay, az;                 // 加速度计测量值
static const float gx_bias_dps = -4.35f; // 本车静止时 X 轴零偏，单位 °/s
static float gx, gy, gz;                 // 陀螺仪测量值
static float temperature;                // 温度测量值
static float yaw, pitch, roll;           // 姿态角测量值 单位°
// 定义互补滤波系数
static const float alpha = 0.99f; // 互补滤波系数

// 向mpu6050的寄存器读写数据
static void reg_write(uint8_t reg, uint8_t data);
static uint8_t reg_read(uint8_t reg);
static int reg_read_bytes(uint8_t reg, uint8_t *buf, uint16_t len);

// 航向回传累计有效的 Gz 原码。电脑按无符号差分处理回绕，短时丢包仍能取得累计增量。
static uint32_t gyro_z_raw_sum;
static uint8_t yaw_errors;
static uint8_t gyro_z_calibrated = 0;         // 标记是否完成了陀螺仪零偏移校准
static float gyro_z_offset = 0.0f;            // 存储陀螺仪零偏移值
static uint32_t gyro_z_calibration_count = 0; // 计数器，用于计算零偏移平均值
static float gyro_z_sum = 0.0f;               // 累加陀螺仪测量值，用于计算零偏移平均值
// mpu6050 GZ计算零偏移并校准
static void GyroZ_Calibration(float gz_raw);

#define MPU_SCL GPIO_Pin_8
#define MPU_SDA GPIO_Pin_9
#define MPU_PINS (MPU_SCL | MPU_SDA)

// 上电时只检查本工程的单主机 I2C1。轮询有上限，无需依赖 SysTick。
static int i2c1_idle(void)
{
    for (unsigned n = 0; n < 10000u; ++n)
    {
        if ((I2C1->SR2 & I2C_SR2_BUSY) == 0)
            return 1;
    }
    return 0;
}

static int pins_match(uint16_t expected)
{
    for (unsigned n = 0; n < 10000u; ++n)
    {
        if ((GPIOB->IDR & MPU_PINS) == expected)
            return 1;
    }
    return 0;
}

// ST ES096 第 2.8.7 节。仅在首次 START 前、BUSY 持续且两线均高时执行一次。
static int i2c1_startup(I2C_InitTypeDef *cfg)
{
    GPIO_InitTypeDef pins = {0};
    if (!(AFIO->MAPR & AFIO_MAPR_I2C1_REMAP))
        return -1;
    if (i2c1_idle())
        return 0;
    if ((I2C1->SR2 & I2C_SR2_MSL) || !pins_match(MPU_PINS))
        return -2;

    I2C_Cmd(I2C1, DISABLE);
    GPIO_SetBits(GPIOB, MPU_PINS); // 先预置高，避免切换时误拉低
    pins.GPIO_Pin = MPU_PINS;
    pins.GPIO_Speed = GPIO_Speed_2MHz;
    pins.GPIO_Mode = GPIO_Mode_Out_OD;
    GPIO_Init(GPIOB, &pins);
    if (!pins_match(MPU_PINS))
        goto pin_error;

    GPIO_ResetBits(GPIOB, MPU_SDA);
    if (!pins_match(MPU_SCL))
        goto pin_error;
    GPIO_ResetBits(GPIOB, MPU_SCL);
    if (!pins_match(0))
        goto pin_error;
    GPIO_SetBits(GPIOB, MPU_SCL);
    if (!pins_match(MPU_SCL))
        goto pin_error;
    GPIO_SetBits(GPIOB, MPU_SDA);
    if (!pins_match(MPU_PINS))
        goto pin_error;

    pins.GPIO_Mode = GPIO_Mode_AF_OD;
    GPIO_Init(GPIOB, &pins);
    I2C_SoftwareResetCmd(I2C1, ENABLE);
    I2C_SoftwareResetCmd(I2C1, DISABLE);
    I2C_Init(I2C1, cfg); // 软件复位后恢复时序、地址和 PE
    if (!i2c1_idle())
        return -4;
    return 1;

pin_error:
    GPIO_SetBits(GPIOB, MPU_PINS); // 释放两线。失败时外设保持关闭。
    return -3;
}

static int i2c1_startup_status;
static uint8_t sample_valid;
uint8_t App_MPU6050_SampleValid(void) { return sample_valid; }

// mpu6050 使用 I2C 与单片机通信
// 对 mpu6050 进行初始化
void App_MPU6050_Init(void)
{
    // 1.初始化I2C总线 PB8 PB9 -> I2C1
    // 开启重映射时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);
    GPIO_PinRemapConfig(GPIO_Remap_I2C1, ENABLE);
    // 初始化 GPIOB的8 9引脚为复用开漏功能
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_OD;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
    // 初始化 I2C1
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C1, ENABLE);
    I2C_InitTypeDef I2C_InitStructure = {0};
    I2C_InitStructure.I2C_Mode = I2C_Mode_I2C;
    I2C_InitStructure.I2C_ClockSpeed = 400000;                                // 400kHz
    I2C_InitStructure.I2C_DutyCycle = I2C_DutyCycle_2;                        // 占空比
    I2C_InitStructure.I2C_Ack = I2C_Ack_Enable;                               // 使能应答
    I2C_InitStructure.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit; // 7位地址
    I2C_InitStructure.I2C_OwnAddress1 = 0x00;
    I2C_Init(I2C1, &I2C_InitStructure);
    i2c1_startup_status = i2c1_startup(&I2C_InitStructure);
    if (i2c1_startup_status < 0)
        return;

    // 2.对mpu6050进行初始化
    // 2.1 复位mpu6050
    reg_write(0x6B, 0x80);
    Delay(100);
    // 2.2 唤醒
    reg_write(0x6B, 0x00);
    // 2.3 配置 加速度计量程以及陀螺仪量程
    reg_write(0x1C, 0x00); // 加速度计量程设置为 ±2g
    reg_write(0x1B, 0x18); // 陀螺仪量程设置为 ±2000°/s
}
uint32_t App_MPU6050_YawSum(void) { return gyro_z_raw_sum; }
// 第 2 位为上电校准完成标志，第 3 至 7 位为采样失败次数的低 5 位。
uint8_t App_MPU6050_YawFlags(void) { return (uint8_t)((yaw_errors << 3) | (gyro_z_calibrated << 2)); }
float App_MPU6050_YawOffset(void) { return gyro_z_offset; }
float App_MPU6050_GetYaw(void)
{
    return yaw;
}
// 缓存原互补滤波使用的加速度倾角（度），让 B、C、D 复用同一份观测。
static float pitch_a;
float App_MPU6050_GetAccelPitch(void) {return pitch_a;}
float App_MPU6050_GetPitch(void)
{
    return pitch;
}
float App_MPU6050_GetRoll(void)
{
    return roll;
}

// mpu6050的进程函数
void App_MPU6050_Proc(void)
{
    PERIODIC(5) // 进程函数5ms执行一次
    
    App_MPU6050_Update(); // 更新陀螺仪，加速度计测量出来的值
    if (!App_MPU6050_SampleValid())
    {
        ++yaw_errors;
        return; // 如果采样无效，则不进行姿态解算
    }
    // 电机关着、车放稳时测零偏。第一次测好之前仅暂停 Yaw，Pitch 和 Roll 继续更新。
    GyroZ_Calibration(gz);
    if (gyro_z_calibrated)
    {
        // 航向积分和转向控制都扣除零偏；蓝牙遥测仍发原始 gz。
        const float gz_corrected = gz - gyro_z_offset;
        yaw += gz_corrected * 0.005f;
    }

    float pitch_g = pitch + gx * 0.005f;
    float roll_g = roll - gy * 0.005f;

    // 使用加速度计解算欧拉角
    pitch_a = qatan2(ay, az) * (180.0f / 3.14159265358979323846f);
    float roll_a = qatan2(ax, az) * (180.0f / 3.14159265358979323846f);

    // 使用互补滤波融合陀螺仪和加速度计的欧拉角
    pitch = alpha * pitch_g + (1.0f - alpha) * pitch_a;
    roll = alpha * roll_g + (1.0f - alpha) * roll_a;
}
// 更新测量得到的值
void App_MPU6050_Update(void)
{
    sample_valid = 0;
    // 上电恢复失败时跳过读操作，避免再次卡在底层 BUSY 等待。
    if (i2c1_startup_status < 0)
        return;

    // 接收数组
    uint8_t buf[14];
    // 读取寄存器 0x3B 开始的连续 14 个字节
    if (reg_read_bytes(0x3B, buf, 14) != 0)
        return;
    sample_valid = 1;
    int16_t ax_raw = (int16_t)((buf[0] << 8) + buf[1]);
    int16_t ay_raw = (int16_t)((buf[2] << 8) + buf[3]);
    int16_t az_raw = (int16_t)((buf[4] << 8) + buf[5]);
    int16_t temperature_raw = (int16_t)((buf[6] << 8) + buf[7]);
    int16_t gx_raw = (int16_t)((buf[8] << 8) + buf[9]);
    int16_t gy_raw = (int16_t)((buf[10] << 8) + buf[11]);
    int16_t gz_raw = (int16_t)((buf[12] << 8) + buf[13]);

    // int16_t ax_raw = (int16_t)((reg_read(0x3B) << 8) + reg_read(0x3C));
    // int16_t ay_raw = (int16_t)((reg_read(0x3D) << 8) + reg_read(0x3E));
    // int16_t az_raw = (int16_t)((reg_read(0x3F) << 8) + reg_read(0x40));

    // int16_t temperature_raw = (int16_t)((reg_read(0x41) << 8) + reg_read(0x42));

    // int16_t gx_raw = (int16_t)((reg_read(0x43) << 8) + reg_read(0x44));
    // int16_t gy_raw = (int16_t)((reg_read(0x45) << 8) + reg_read(0x46));
    // int16_t gz_raw = (int16_t)((reg_read(0x47) << 8) + reg_read(0x48));

    // 将原始数据转换为实际值
    ax = (float)ax_raw * (2.0f / 32768.0f); // 加速度计量程为 ±2g
    ay = (float)ay_raw * (2.0f / 32768.0f);
    az = (float)az_raw * (2.0f / 32768.0f);

    temperature = (float)temperature_raw / 340.0f + 36.53f; // 温度补偿

    gx = (float)gx_raw * (2000.0f / 32768.0f) - gx_bias_dps; // 陀螺仪量程为 ±2000°/s
    gy = (float)gy_raw * (2000.0f / 32768.0f);
    gyro_z_raw_sum += (uint32_t)(int32_t)gz_raw;
    gz = (float)gz_raw * (2000.0f / 32768.0f);
}

float App_MPU6050_GetAx(void)
{
    return ax;
}
float App_MPU6050_GetAy(void)
{
    return ay;
}
float App_MPU6050_GetAz(void)
{
    return az;
}
float App_MPU6050_GetTemperature(void)
{
    return temperature;
}
float App_MPU6050_GetGx(void)
{
    return gx;
}
float App_MPU6050_GetGy(void)
{
    return gy;
}
float App_MPU6050_GetGz(void)
{
    return gz;
}

static void reg_write(uint8_t reg, uint8_t data)
{
    uint8_t buf[2] = {reg, data};
    My_I2C_SendBytes(I2C1, 0xd0, buf, 2);
}
static uint8_t reg_read(uint8_t reg)
{
    My_I2C_SendBytes(I2C1, 0xd0, &reg, 1);
    uint8_t regvalue;
    My_I2C_ReceiveBytes(I2C1, 0xd0, &regvalue, 1);
    return regvalue;
}
static int reg_read_bytes(uint8_t reg, uint8_t *buf, uint16_t len)
{
    // 发送寄存器地址
    if (My_I2C_SendBytes(I2C1, 0xd0, &reg, 1) != 0)
    {
        return -1; // 发送寄存器地址失败
    }
    // 接收数据
    if (My_I2C_ReceiveBytes(I2C1, 0xd0, buf, len) != 0)
    {
        return -2; // 接收数据失败
    }
    return 0;
}
// 连续 1000 个样本（5 秒）求平均作为零偏。期间读数跳动超过 3 度/秒，
// 说明车被拿着或碰到了，丢掉重来。开机后测一次，以后每次放稳满 5 秒再更新。
// 电机开着时车身一直在抖，测出来不准，所以不测。
static void GyroZ_Calibration(float gz_raw)
{
    static float low, high;
    if (App_Motor_IsRequested())
    {
        gyro_z_calibration_count = 0;
        return;
    }
    if (gyro_z_calibration_count == 0)
    {
        gyro_z_sum = 0.0f;
        low = high = gz_raw;
    }
    if (gz_raw < low) low = gz_raw;
    if (gz_raw > high) high = gz_raw;
    if (high - low > 3.0f)
    {
        gyro_z_calibration_count = 0;
        return;
    }
    // 累加本次 Z 轴角速度（°/s）
    gyro_z_sum += gz_raw;
    gyro_z_calibration_count++;
    if (gyro_z_calibration_count >= 1000)
    {
        gyro_z_offset = gyro_z_sum / gyro_z_calibration_count; // 计算平均值作为零偏移
        gyro_z_calibrated = 1;                                 // 标记校准完成
        gyro_z_calibration_count = 0;
    }
}
