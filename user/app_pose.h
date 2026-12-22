#ifndef APP_POSE_H
#define APP_POSE_H
#include <stdint.h>
// 轮轴中心相对起点的位置，单位米。初始前方为 +X，左方为 +Y。
typedef struct {
    float x,y,yaw;
    uint32_t ms;
    uint8_t ready,rejected,gap,epoch;
} Pose;
const Pose *Pose_Read(void);
void Pose_Update(uint32_t ms);
void Pose_Zero(void);
#endif
