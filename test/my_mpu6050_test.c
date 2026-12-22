#include "my_mpu6050_test.h"
#include "app_mpu6050.h"
#include "app_usart2.h"
#include "usart.h"
#include "task.h"
#include "delay.h"
#include "app_encoder.h"
#include "math.h"

#define WHEEL_RADIUS  0.032f
#define WHEEL_TRACK   0.16f
#define RAD_TO_DEG    57.29578f
#define YAW_THRESHOLD  20.0f
#define COUNT_LIMIT    10

#define ACC_X_OFFSET    0.02565675f
#define ACC_Y_OFFSET    0.0097999f
#define ACC_Z_OFFSET    0.0908155f

#define ACC_X_SCALE     1.00112605f
#define ACC_Y_SCALE     0.9981240f
#define ACC_Z_SCALE     1.0176741f
#define ACC_WINDOW_SIZE 100
#define DEG_TO_RAD  0.01745329252f
#define GRAVITY     9.8f

#define PITCH_TAU 0.1f

#define ACC_FILTER_SIZE 15

#define RMS_WINDOW_SIZE 72

#define RMS_MIN_THRESHOLD 0.1f


typedef struct
{
    float buffer[ACC_FILTER_SIZE];
    float sum;
    uint8_t index;
    uint8_t count;
} MovingAverage_t;
typedef struct
{
    float buffer[RMS_WINDOW_SIZE];
    uint16_t index;
    uint16_t count;
} RMS_Filter_t;

static uint64_t last_time = 0;
static float yaw = 0.0f; // 初始化偏航角为0
static void Gyro_Calibration(float *gx_offset,
                             float *gz_offset);
static float Encoder_GetYawSpeed(float speed_l, float speed_r);
static uint8_t Detect_WheelSlip(float yaw_diff);
static float Encoder_GetLinearSpeed(float speed_l, float speed_r);
static float Encoder_GetLinearAccel(float linear_speed, float dt);
static float Accel_Calibration(float raw,
                               float offset,
                               float scale);
static float Accel_GetMagnitude(float ax,
                                float ay,
                                float az);
static float Accel_GetStdDev(float *data, uint16_t len);
static float Accel_UpdateStdDev(float mag);
static float Accel_GravityCompensation(float ay, float pitch);
static float Accel_GetPitch(float ay, float az);
static float Pitch_ComplementaryFilter(float gx,
                                       float pitch_acc,
                                       float dt);
                                       static float Accel_HighPassFilter(float input, float dt);

static float Accel_MovingAverage(MovingAverage_t *filter,
                                 float input);
static float Accel_GetRMS(float *data, uint16_t len);

static float Accel_UpdateRMS(RMS_Filter_t *filter,
                             float input);

static float Accel_GetRMSRatio(float encoder_rms,
                               float body_rms);

void Contact_Test(void)
{
    // 初始化串口
    App_USART2_Init();
    // 初始化MPU6050
    App_MPU6050_Init();
    // 初始化编码器
    App_Encoder_Init();

    float gx_offset = 0.0f;
    float gz_offset = 0.0f;
    Delay(2000);
    Gyro_Calibration(&gx_offset, &gz_offset); // 调用陀螺仪校准函数
    last_time = GetUs(); // 获取当前时间

    MovingAverage_t encoder_filter = {0};
    MovingAverage_t body_filter = {0};
    RMS_Filter_t encoder_rms_filter = {0};
    RMS_Filter_t body_rms_filter = {0};

    while (1)
    {
        uint64_t current_time = GetUs();
        float dt = (current_time - last_time) * 0.000001f; // 转换为秒
        App_MPU6050_Update(); // 更新MPU6050数据
        // 读取加速度计和陀螺仪数据
        float GZ = App_MPU6050_GetGz() - gz_offset; // 减去零偏移
        float GX = App_MPU6050_GetGx() - gx_offset; // 减去零偏移
        yaw += GZ * dt; // 积分计算偏航角
        last_time = current_time;

        // 获取编码器速度
        float speed_l = App_Encoder_GetSpeed_L(); // 左轮速度
        float speed_r = App_Encoder_GetSpeed_R(); // 右轮速度
        // 计算理论偏航角速度
        float yaw_speed = -Encoder_GetYawSpeed(speed_l, speed_r);
        float yaw_error = fabsf(yaw_speed - GZ); // 计算偏航角速度误差
        float yaw_diff = fabsf(yaw_speed) - fabsf(GZ);
        uint8_t slip = Detect_WheelSlip(yaw_diff); // 检测轮胎打滑
        float linear_speed = Encoder_GetLinearSpeed(speed_l, speed_r);
        float linear_accel = Encoder_GetLinearAccel(linear_speed, dt);
        float encoder_acc_hp = Accel_HighPassFilter(linear_accel, dt);
// 三轴加速度校准
float ax = Accel_Calibration(App_MPU6050_GetAx(),
                             ACC_X_OFFSET, ACC_X_SCALE);

float ay = Accel_Calibration(App_MPU6050_GetAy(),
                             ACC_Y_OFFSET, ACC_Y_SCALE);

float az = Accel_Calibration(App_MPU6050_GetAz(),
                             ACC_Z_OFFSET, ACC_Z_SCALE);
// 使用加速度计计算俯仰角
float pitch_acc = Accel_GetPitch(ay, az);
float pitch = Pitch_ComplementaryFilter(GX, pitch_acc, dt);
float body_acc = Accel_GravityCompensation(ay, pitch);
float forward_acc = -body_acc;

float encoder_filtered =
    Accel_MovingAverage(&encoder_filter, encoder_acc_hp);

float body_filtered =
    Accel_MovingAverage(&body_filter, forward_acc);

float encoder_rms =
    Accel_UpdateRMS(&encoder_rms_filter, encoder_filtered);

float body_rms =
    Accel_UpdateRMS(&body_rms_filter, body_filtered);
float rms_ratio =
    Accel_GetRMSRatio(encoder_rms, body_rms);
// 计算合加速度
float mag = Accel_GetMagnitude(ax, ay, az);
// 更新滑动窗口并计算标准差
float std_dev = Accel_UpdateStdDev(mag);
// 串口输出
My_USART_Printf(USART2,
                "%.4f,%.4f,%.4f,%.4f,%.4f,%.3f\n",
                linear_speed,
                encoder_rms,
                body_rms,
                rms_ratio,
                std_dev,
                dt * 1000.0f);
 
        Delay(5); // 每5ms执行一次
    }
}
static void Gyro_Calibration(float *gx_offset,
                             float *gz_offset)
{
    float sum_gx = 0.0f; // 用于累加陀螺仪X轴数据
    float sum_gz = 0.0f; // 用于累加陀螺仪Z轴数据
    for (int16_t i = 0; i < 500; i++)
    {
        App_MPU6050_Update();// 更新MPU6050数据
        float GX = App_MPU6050_GetGx();
        sum_gx += GX; // 累加陀螺仪X轴数据
        float GZ = App_MPU6050_GetGz();
        sum_gz += GZ; // 累加陀螺仪Z轴数据
        Delay(5); // 每5ms执行一次
    }
    float average_gx = sum_gx / 500.0f; // 计算平均值
    float average_gz = sum_gz / 500.0f; // 计算平均值
    *gx_offset = average_gx;
    *gz_offset = average_gz;
}
static float Encoder_GetYawSpeed(float speed_l, float speed_r)
{
    // 计算左右轮胎的线速度
    float v_l = speed_l * WHEEL_RADIUS; // 左轮线速度
    float v_r = speed_r * WHEEL_RADIUS; // 右轮线速度
    // 计算车身偏航角速度
    float yaw_speed = (v_r - v_l) / WHEEL_TRACK; // 偏航角速度
    // 转换成°
    yaw_speed *= RAD_TO_DEG; // 转换为角速度（°/s）
    return yaw_speed;
}
static uint8_t Detect_WheelSlip(float yaw_diff)
{
    // 定义能够保留上一次结果的计数器
    static uint8_t slip_counter = 0;
    // 判断偏航角速度差值是否超过阈值
    if (yaw_diff > YAW_THRESHOLD)
    {   
        if (slip_counter < COUNT_LIMIT)
        {
            slip_counter++;
        }
        
        if (slip_counter >= COUNT_LIMIT)
        {
            return 1; // 检测到轮胎打滑
        }
    }
    else
    {
        slip_counter = 0; // 重置计数器
    }
    return 0; // 未检测到轮胎打滑
}

static float Encoder_GetLinearSpeed(float speed_l, float speed_r)
{
    // 计算左右轮胎的线速度
    float v_l = speed_l * WHEEL_RADIUS; // 左轮线速度
    float v_r = speed_r * WHEEL_RADIUS; // 右轮线速度
    // 计算车身线速度
    float linear_speed = (v_l + v_r) / 2.0f; // 线速度
    return linear_speed;
}
static float Encoder_GetLinearAccel(float linear_speed, float dt)
{
    // 定义静态变量保存上一次的线速度
    static float last_linear_speed = 0.0f;
    static uint8_t initialized = 0; // 标记是否已初始化
    // 首次调用或时间间隔异常
    if (!initialized || dt <= 0.0f)
    {
        last_linear_speed = linear_speed;
        initialized = 1;
        return 0.0f;
    }
    // 计算线加速度
    float linear_accel = (linear_speed - last_linear_speed) / dt; // 线加速度
    last_linear_speed = linear_speed; // 更新上一次的线速度
    return linear_accel;
}
static float Accel_Calibration(float raw,
                               float offset,
                               float scale)
{
    return (raw - offset) / scale;
}
static float Accel_GetMagnitude(float ax,
                                float ay,
                                float az)
{
    return sqrtf(ax * ax + ay * ay + az * az);
}
static float Accel_GetStdDev(float *data, uint16_t len)
{
    float sum = 0.0f;
    float mean = 0.0f;
    float variance = 0.0f;
    // 判断数组长度是否为0
    if (len == 0)
    {
        return 0.0f; // 返回0表示标准差无法计算
    }
    // 计算平均值
    for (uint16_t i = 0; i < len; i++)
    {
        sum += data[i];
    }
    mean = sum / len;
    // 计算方差
    for (uint16_t i = 0; i < len; i++)
    {
        float diff = data[i] - mean;
        variance += diff * diff;
    }
    variance /= len;
    // 返回标准差
    return sqrtf(variance);
}
static float Accel_UpdateStdDev(float mag)
{
    static float buffer[ACC_WINDOW_SIZE];

    static uint16_t index = 0;
    static uint16_t count = 0;
    // 将新的加速度合量值存入缓冲区
    buffer[index] = mag;
    // 更新索引和计数器
    index = (index + 1) % ACC_WINDOW_SIZE;
    // 更新有效数据数量
    if (count < ACC_WINDOW_SIZE)
    {
        count++;
    }
    if (count == ACC_WINDOW_SIZE)
    {
        return Accel_GetStdDev(buffer, ACC_WINDOW_SIZE);
    }
    else
    {
        return -1.0f; // 数据不足，返回-1表示标准差无法计算
    }
}
static float Accel_GravityCompensation(float ay, float pitch)
{
    // 将俯仰角从度转换为弧度
    float pitch_rad = pitch * DEG_TO_RAD;
    // 计算重力分量在y轴的影响
    float gravity_compensation = GRAVITY * sinf(pitch_rad);
    // 返回补偿后的加速度值
    return ay * GRAVITY - gravity_compensation;
}
static float Accel_GetPitch(float ay, float az)
{
    // 使用反正切函数计算俯仰角
    float pitch_rad = atan2f(ay, az);
    // 将弧度转换为度
    float pitch_deg = pitch_rad * RAD_TO_DEG;
    return pitch_deg;
}
static float Pitch_ComplementaryFilter(float gx,
                                       float pitch_acc,
                                       float dt)
{
    static float pitch = 0.0f;
    static uint8_t initialized = 0;
    // 首次调用
    if (!initialized)
    {
        pitch = pitch_acc; // 初始化俯仰角为加速度计计算的值
        initialized = 1;
        return pitch;
    }
    // 判断dt是否有效
    if (dt <= 0.0f)
    {
        return pitch; // 返回上一次的俯仰角
    }
    // 使用互补滤波器更新俯仰角
    // 计算滤波系数
    float alpha = PITCH_TAU / (PITCH_TAU + dt);
    // 更新俯仰角
    // 将陀螺仪积分得到的角度变化量与加速度计计算的俯仰角进行融合   
    // 陀螺仪角度
    float pitch_gyro = pitch + gx * dt; // 使用陀螺仪积分计算俯仰角
    // 互补滤波器融合
    pitch = alpha * pitch_gyro + (1.0f - alpha) * pitch_acc;

    return pitch;
}
static float Accel_HighPassFilter(float input, float dt)
{
    // 定义静态变量保存上一次的输入和输出
    static float last_input = 0.0f;
    static float last_output = 0.0f;
    // 判断是否为首次调用
    static uint8_t initialized = 0;
    if (!initialized)
    {
        last_input = input;
        last_output = 0.0f;
        initialized = 1;
        return 0.0f; // 首次调用返回0
    }
    // 判断dt是否有效
    if (dt <= 0.0f)
    {
        return last_output; // 返回上一次的输出
    }
    // 计算滤波系数
    float alpha = PITCH_TAU / (PITCH_TAU + dt);
    // 高通滤波器公式
    float output = alpha * (last_output + input - last_input);
    // 更新上一次的输入和输出
    last_input = input;
    last_output = output;
    // 返回滤波结果
    return output;
}
static float Accel_MovingAverage(MovingAverage_t *filter,
                                 float input)
{
    // 1. 从总和中减去即将被覆盖的旧数据
    filter->sum -= filter->buffer[filter->index];
    // 2. 将新数据存入缓冲区
    filter->buffer[filter->index] = input;
    // 3. 将新数据加到总和中
    filter->sum += input;
    // 4. 更新索引
    filter->index = (filter->index + 1) % ACC_FILTER_SIZE;
    // 5. 更新有效数据数量
    if (filter->count < ACC_FILTER_SIZE)
    {
        filter->count++;
    }
    // 6. 计算并返回平均值
    return filter->sum / filter->count;
}
static float Accel_GetRMS(float *data, uint16_t len)
{
    float sum_squares = 0.0f;
    // 判断数组长度是否为0
    if (len == 0)
    {
        return 0.0f; // 返回0表示RMS无法计算
    }
    // 计算平方和
    for (uint16_t i = 0; i < len; i++)
    {
        sum_squares += data[i] * data[i];
    }
    // 计算均方根
    float rms = sqrtf(sum_squares / len);
    return rms;
}

static float Accel_UpdateRMS(RMS_Filter_t *filter,
                             float input)
{
    // 1. 将新数据存入缓冲区
    filter->buffer[filter->index] = input;
    // 2. 更新索引
    filter->index = (filter->index + 1) % RMS_WINDOW_SIZE;
    // 3. 更新有效数据数量
    if (filter->count < RMS_WINDOW_SIZE)
    {
        filter->count++;
    }
    // 4. 计算并返回RMS值
    return Accel_GetRMS(filter->buffer, filter->count);
}

static float Accel_GetRMSRatio(float encoder_rms,
                               float body_rms)
{
    // 判断编码器RMS是否足够大
    if (encoder_rms < RMS_MIN_THRESHOLD)
    {
        return -1.0f; // 返回-1表示RMS比率无法计算
    }
    // 计算并返回RMS比率
    return body_rms / encoder_rms;
}
