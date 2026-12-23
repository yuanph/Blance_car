#ifndef APP_LINE_H
#define APP_LINE_H
#include <stdint.h>
// 空闲、等待上位机确认、转向、直行、停稳、完成、人工取消及各项异常。
enum { LINE_IDLE,LINE_WAIT,LINE_ALIGN,LINE_RUN,LINE_SETTLE,LINE_DONE,
       LINE_CANCEL,LINE_LINK,LINE_SENSOR,LINE_DEVIATION,LINE_TIMEOUT,LINE_REFUSED,LINE_STALLED,
       LINE_STALE,LINE_ORIGIN,LINE_MOVING };
#define LINE_RAMP_M_S2 0.25f
typedef struct {
    int16_t mm;
    uint16_t config;
    uint8_t state,slow;
    uint8_t curve; // 1 表示当前任务走的是圆弧
    int8_t nudge; // 直线起步“推一下”：+1 向前推，-1 向后推，0 不推
    float accel; // 速度斜坡的前馈加速度，m/s²
    float correction; // 编码器位移反馈对持续速度误差的补偿，m/s²
} LineInfo;
const LineInfo *Line_Read(void);
void Line_Command(const char *s);
void Line_Stop(void);
void Line_Clear(void);
void Line_Update(float velocity);
#endif
