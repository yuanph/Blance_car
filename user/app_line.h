#ifndef APP_LINE_H
#define APP_LINE_H
#include <stdint.h>
// 空闲、等待上位机确认、转向、直行、停稳、完成、人工取消及各项异常。
enum { LINE_IDLE,LINE_WAIT,LINE_ALIGN,LINE_RUN,LINE_SETTLE,LINE_DONE,
       LINE_CANCEL,LINE_LINK,LINE_SENSOR,LINE_DEVIATION,LINE_TIMEOUT,LINE_REFUSED,LINE_STALLED,
       LINE_STALE,LINE_ORIGIN,LINE_MOVING };
typedef struct { int16_t mm; uint16_t config; uint8_t state; float accel; } LineInfo;
const LineInfo *Line_Read(void);
void Line_Command(const char *s);
void Line_Stop(void);
void Line_Clear(void);
void Line_Update(float velocity);
#endif
