#ifndef APP_PITCH_H
#define APP_PITCH_H
#include <stdint.h>
typedef struct {
    float deg[4]; // 依次为 A 互补、B 卡尔曼、C 自适应、D 轮速补偿自适应，单位为度。
    // 依次表示反馈源编号、预热完成、明显降权、本周期已补偿。
    uint8_t active, ready, adaptive, compensated;
} PitchSnapshot;
// 角度单位为度，gx 为度/秒，三轴加速度为 g，车轴速度为米/秒。
void Pitch_Update(float original, float gx, float ax, float ay, float az,
                  float accelAngle, float axleSpeed, uint8_t valid);
// 0 至 3 对应 A 至 D。切换成功返回 1，拒绝时保留原选择并返回 0。
uint8_t Pitch_Select(uint8_t index);
// 返回本周期的只读结果；下一次更新会刷新同一块内存。
const PitchSnapshot *Pitch_Read(void);
#endif
