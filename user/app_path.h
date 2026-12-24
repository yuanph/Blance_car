#ifndef APP_PATH_H
#define APP_PATH_H
#include <stdint.h>
// 沿折线行驶：只做计算，不碰硬件。单位：米、度、m/s、rad/s。
#define PATH_MAX 128            // 点间距 10 cm 时约可存 12.8 m
typedef enum { PATH_EMPTY, PATH_RUN, PATH_DONE, PATH_LOST } PathState;
// turn 是希望车身实际转多快；spin=1 表示正在原地转向（这段时间路程不增加）。
typedef struct { float v, turn; PathState state; int spin; } PathCmd;
void Path_Clear(void);
int Path_Add(float x, float y);   // 成功返回 1；满了返回 0
int Path_Start(float cruise);     // 给每个点算好速度；至少两个点才能开始
PathCmd Path_Step(float x, float y, float yaw_deg, float speed); // speed 是车实际前进速度
float Path_Progress(void);        // 已经走过的路线长度
float Path_Length(void);
int Path_Corners(void);           // 路线上需要停下原地掉头的地方有几个
#endif
