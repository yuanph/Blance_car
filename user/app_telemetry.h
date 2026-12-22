#ifndef APP_TELEMETRY_H
#define APP_TELEMETRY_H

#include <stdint.h>

/* Wire format v1, little-endian. Offsets are checked in app_telemetry.c. */
typedef struct {
    uint8_t sync[2], version, flags;
    uint16_t sequence, skipped;
    uint32_t tick_ms;
    uint16_t control_us, control_max_us;
    float ax, ay, az, gx, gy, gz, temp, pitch, roll, yaw;
    float pos_l, pos_r, motor_l, motor_r, battery;
    float pwm_l, pwm_r, volt_l, volt_r, target_l, target_r;
    float err_l, err_r, sum_l, sum_r;
    float speed_sp, speed, speed_err, speed_sum, speed_out;
    float angle_sp, angle_err, angle_sum;
    float rate_sp, rate_err, rate_sum, rate_out;
    float accel_sp, wheel_sp;
    float turn_sp, turn_err, turn_sum, turn_out;
    float control_l, control_r;
    uint8_t motor_max_ms, dma_errors;
    uint16_t crc;
} TelemetryFrame;

void App_Telemetry_Init(void);
/* Main loop only. The active frame finishes before a format change. */
void App_Telemetry_SetFast(uint8_t mode) /* 0 完整，1 高速，2 轮速，3 跟踪，4 航向，5 四路俯仰，6 位置，7 直线实验 */;
void App_Telemetry_Proc(void);
/* Only called by the main loop. A non-null pointer is valid for that call site only. */
TelemetryFrame *App_Telemetry_Motor(uint32_t now_ms);
TelemetryFrame *App_Telemetry_Control(uint32_t now_us);

#endif
