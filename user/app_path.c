#include "app_path.h"
#include <math.h>

#define LOOK_M      0.20f   // 前视距离：车盯着路线上前方这么远的一点
#define SLOW_M_S    0.05f   // 最低速度，太慢时电机可能推不动
#define BRAKE       0.10f   // 进弯和到终点前按这个减速度提前降速，m/s²
#define BEND_RAD_S  0.35f   // 弯太急时降速，使转向速度不超过这个值
#define BEND_MIN    0.12f   // 过弯最低指令速度。实车指令 0.09 左右时容易停住不动
#define TURN_MAX    1.30f   // 行驶中实际转向速度上限 rad/s
#define SPIN        0.43f   // 原地对准方向时的转向速度 rad/s
#define BEHIND_RAD  (120 * RAD) // 目标点偏到身后这么多才原地掉头（路线折返）
#define LOST_M      0.25f   // 离路线超过这个距离就放弃
#define ARRIVE_M    0.04f
#ifndef LEAD_S
#define LEAD_S      0.5f    // 提前刹车的时间，秒
#endif
#define RAD         0.01745329252f

static float px[PATH_MAX], py[PATH_MAX];
static float at[PATH_MAX];    // 从起点累计的路程
static float vlim[PATH_MAX];  // 走到这个点时应有的速度
static float progress, top;
static int n, seg;
static PathState state;

void Path_Clear(void) { n = seg = 0; progress = 0; state = PATH_EMPTY; }
float Path_Progress(void) { return progress; }
float Path_Length(void) { return n ? at[n - 1] : 0; }

int Path_Add(float x, float y)
{
    float d = 0;
    if (n >= PATH_MAX) return 0;
    if (n) {
        float dx = x - px[n - 1], dy = y - py[n - 1];
        d = sqrtf(dx * dx + dy * dy);
        if (d < 0.01f) return 1; // 忽略重复点，避免除以零
        d += at[n - 1];
    }
    px[n] = x; py[n] = y; at[n] = d; n++;
    return 1;
}

int Path_Start(float cruise)
{
    if (n < 2) return 0;
    top = cruise;
    for (int i = 0; i < n; i++) vlim[i] = cruise;
    // 每个拐点：相邻两段方向差得越多，速度越低。
    for (int i = 1; i < n - 1; i++) {
        float a = atan2f(py[i + 1] - py[i], px[i + 1] - px[i])
                - atan2f(py[i] - py[i - 1], px[i] - px[i - 1]);
        float bend = fabsf(atan2f(sinf(a), cosf(a))) / (0.5f * (at[i + 1] - at[i - 1]));
        if (bend * cruise > BEND_RAD_S) vlim[i] = BEND_RAD_S / bend;
        if (vlim[i] < BEND_MIN) vlim[i] = cruise < BEND_MIN ? cruise : BEND_MIN;
    }
    // 从终点往回推，让前面的点提前减速。
    vlim[n - 1] = SLOW_M_S;
    for (int i = n - 2; i >= 0; i--) {
        float reach = sqrtf(vlim[i + 1] * vlim[i + 1] + 2 * BRAKE * (at[i + 1] - at[i]));
        if (vlim[i] > reach) vlim[i] = reach;
    }
    seg = 0; progress = 0; state = PATH_RUN;
    return 1;
}

// 路程 s 处的点。超过终点时沿最后一段延长，避免临近终点时方向乱跳。
static void pointAt(float s, float *x, float *y)
{
    int i = seg;
    while (i < n - 2 && at[i + 1] < s) i++;
    float t = (s - at[i]) / (at[i + 1] - at[i]);
    if (t < 0) t = 0;
    *x = px[i] + t * (px[i + 1] - px[i]);
    *y = py[i] + t * (py[i + 1] - py[i]);
}

PathCmd Path_Step(float x, float y, float yaw_deg, float speed)
{
    PathCmd c = {0, 0, PATH_EMPTY};
    c.state = state;
    if (state != PATH_RUN) return c;

    // 1. 找车在路线上走到哪了。只向前找一小段，路线交叉时不会跳到别处。
    float best = 1e9f, bestS = progress;
    int bestI = seg;
    for (int i = seg; i < n - 1 && at[i] <= progress + 0.40f; i++) {
        float dx = px[i + 1] - px[i], dy = py[i + 1] - py[i];
        float len = at[i + 1] - at[i];
        float t = ((x - px[i]) * dx + (y - py[i]) * dy) / (len * len);
        if (t < 0) t = 0;
        if (t > 1) t = 1;
        float ex = x - px[i] - t * dx, ey = y - py[i] - t * dy;
        float d = sqrtf(ex * ex + ey * ey);
        if (d < best) { best = d; bestI = i; bestS = at[i] + t * len; }
    }
    if (bestS > progress) { progress = bestS; seg = bestI; }
    if (best > LOST_M) { c.state = state = PATH_LOST; return c; }

    float left = at[n - 1] - progress;
    if (left < ARRIVE_M) { c.state = state = PATH_DONE; return c; }

    // 2. 取前方一点，算它相对车头偏了多少角度。
    float tx, ty;
    pointAt(progress + LOOK_M, &tx, &ty);
    float dist = sqrtf((tx - x) * (tx - x) + (ty - y) * (ty - y));
    float a = atan2f(ty - y, tx - x) - yaw_deg * RAD;
    a = atan2f(sinf(a), cosf(a)); // 收到正负 180 度之内

    // 3. 只有目标点到了身后（路线折返）才原地掉头；其余情况边走边转。
    if (fabsf(a) > BEHIND_RAD) {
        c.turn = a > 0 ? SPIN : -SPIN;
        return c;
    }

    // 4. 速度取“这一段该有的速度”和“终点前刹得住的速度”中较小的一个。
    int j = seg;
    while (j < n - 2 && at[j + 1] < progress) j++;
    float t = (progress - at[j]) / (at[j + 1] - at[j]);
    float v = vlim[j] + t * (vlim[j + 1] - vlim[j]);
    // 车的反应约慢 1.1 秒，刹车距离要把这段算进去（与直线模式相同）。
    float delay = 0.25f * 1.1f;
    // 车减速很慢。按现在的实际速度，先扣掉“下命令后还会滑出去的距离”再刹车。
    float ahead = left - (speed > 0 ? speed : 0) * LEAD_S;
    if (ahead < 0) ahead = 0;
    float stop = 0.5f * ahead / (sqrtf(delay * delay + 0.5f * ahead) + delay);
    if (v > stop) v = stop;
    if (v < SLOW_M_S) v = SLOW_M_S;
    if (v > top) v = top;

    // 5. 按“刚好画一个圆弧经过目标点”算转向。
    // 用车的实际速度，不用计划速度：车往前走多快就转多快，停住或后退晃动时不转。
    if (speed > 0.35f) speed = 0.35f;
    if (speed < 0) speed = 0;
    if (dist < 0.10f) dist = 0.10f;
    // 偏角超过 90 度时按 90 度算，避免偏得越多反而转得越慢。
    float side = a > 90 * RAD ? 1 : a < -90 * RAD ? -1 : sinf(a);
    float turn = 2 * speed * side / dist;
    if (turn > TURN_MAX) turn = TURN_MAX;
    if (turn < -TURN_MAX) turn = -TURN_MAX;
    c.v = v; c.turn = turn;
    return c;
}
