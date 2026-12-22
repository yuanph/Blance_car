#include "qmath.h"
#include <stdint.h>

#if defined(__CC_ARM) || defined(__ARMCC_VERSION)
#define QM_INLINE static __forceinline
#define QM_CLZ(x) __clz(x)
#elif defined(__GNUC__)
#define QM_INLINE static inline __attribute__((always_inline))
#define QM_CLZ(x) ((uint32_t)__builtin_clz(x))
#else
#error "qmath requires a 32-bit count-leading-zeros intrinsic"
#endif

/* IEEE 754 单精度。按位取绝对值和符号，保留负零。 */
typedef union {
    float f;
    uint32_t u;
} FloatBits;

#define SIGN_BIT    0x80000000u
#define FRAC_MASK   0x007fffffu
#define HIDDEN_BIT  0x00800000u
#define INF_BITS    0x7f800000u
#define NAN_BITS    0x7fc00000u
#define ONE_BITS    0x3f800000u
#define PI_BITS     0x40490fdbu
#define HALF_PI_BITS 0x3fc90fdbu
#define SMALL_BITS  0x3a800000u  /* 2^-10 */
#define LARGE_BITS  0x43800000u  /* 256 */
#define QUARTER     0x01000000u  /* 一圈为 2^26 个相位单位 */

/* round(2^22 * sin(i * π / 512))，含第一象限的两个端点。 */
static const uint32_t sin_q22[257] = {
          0u,   25736u,   51471u,   77203u,  102933u,  128659u,  154381u,  180096u,
     205805u,  231506u,  257198u,  282880u,  308552u,  334212u,  359860u,  385494u,
     411114u,  436718u,  462305u,  487876u,  513428u,  538960u,  564472u,  589963u,
     615432u,  640878u,  666299u,  691696u,  717066u,  742410u,  767725u,  793011u,
     818268u,  843494u,  868688u,  893849u,  918977u,  944070u,  969128u,  994149u,
    1019133u, 1044078u, 1068984u, 1093850u, 1118674u, 1143457u, 1168196u, 1192892u,
    1217542u, 1242147u, 1266705u, 1291215u, 1315677u, 1340089u, 1364450u, 1388761u,
    1413018u, 1437223u, 1461374u, 1485469u, 1509509u, 1533492u, 1557417u, 1581284u,
    1605091u, 1628837u, 1652522u, 1676145u, 1699705u, 1723201u, 1746632u, 1769997u,
    1793296u, 1816527u, 1839690u, 1862783u, 1885807u, 1908759u, 1931639u, 1954447u,
    1977181u, 1999841u, 2022425u, 2044934u, 2067365u, 2089718u, 2111993u, 2134188u,
    2156303u, 2178337u, 2200289u, 2222157u, 2243943u, 2265643u, 2287259u, 2308788u,
    2330230u, 2351585u, 2372851u, 2394028u, 2415115u, 2436110u, 2457014u, 2477826u,
    2498544u, 2519168u, 2539697u, 2560131u, 2580468u, 2600708u, 2620851u, 2640894u,
    2660838u, 2680682u, 2700425u, 2720067u, 2739605u, 2759041u, 2778373u, 2797600u,
    2816722u, 2835738u, 2854647u, 2873449u, 2892143u, 2910727u, 2929202u, 2947567u,
    2965821u, 2983963u, 3001993u, 3019909u, 3037712u, 3055401u, 3072975u, 3090433u,
    3107774u, 3124999u, 3142106u, 3159094u, 3175964u, 3192714u, 3209344u, 3225853u,
    3242241u, 3258506u, 3274649u, 3290669u, 3306565u, 3322336u, 3337982u, 3353502u,
    3368897u, 3384164u, 3399304u, 3414316u, 3429199u, 3443954u, 3458578u, 3473073u,
    3487436u, 3501669u, 3515769u, 3529737u, 3543573u, 3557275u, 3570842u, 3584276u,
    3597575u, 3610738u, 3623765u, 3636656u, 3649409u, 3662026u, 3674504u, 3686844u,
    3699046u, 3711108u, 3723030u, 3734813u, 3746454u, 3757955u, 3769314u, 3780531u,
    3791606u, 3802538u, 3813327u, 3823972u, 3834474u, 3844831u, 3855043u, 3865110u,
    3875032u, 3884807u, 3894437u, 3903920u, 3913255u, 3922444u, 3931485u, 3940378u,
    3949122u, 3957718u, 3966165u, 3974462u, 3982610u, 3990608u, 3998455u, 4006152u,
    4013699u, 4021094u, 4028338u, 4035430u, 4042370u, 4049158u, 4055793u, 4062276u,
    4068606u, 4074783u, 4080806u, 4086676u, 4092391u, 4097953u, 4103360u, 4108613u,
    4113712u, 4118655u, 4123443u, 4128076u, 4132554u, 4136876u, 4141042u, 4145053u,
    4148907u, 4152605u, 4156147u, 4159532u, 4162761u, 4165833u, 4168748u, 4171506u,
    4174107u, 4176551u, 4178838u, 4180967u, 4182939u, 4184754u, 4186411u, 4187910u,
    4189252u, 4190436u, 4191462u, 4192330u, 4193041u, 4193593u, 4193988u, 4194225u,
    4194304u
};

/* round(2^22 * atan(i / 256)) */
static const uint32_t atan_q22[257] = {
          0u,   16384u,   32767u,   49150u,   65531u,   81910u,   98286u,  114659u,
     131029u,  147395u,  163757u,  180113u,  196464u,  212809u,  229148u,  245479u,
     261803u,  278120u,  294427u,  310726u,  327016u,  343295u,  359565u,  375823u,
     392070u,  408305u,  424528u,  440739u,  456936u,  473119u,  489288u,  505443u,
     521583u,  537707u,  553815u,  569907u,  585981u,  602039u,  618079u,  634100u,
     650103u,  666087u,  682052u,  697996u,  713921u,  729824u,  745706u,  761567u,
     777406u,  793222u,  809015u,  824786u,  840532u,  856255u,  871954u,  887627u,
     903276u,  918899u,  934496u,  950067u,  965611u,  981128u,  996618u, 1012081u,
    1027515u, 1042921u, 1058298u, 1073647u, 1088966u, 1104255u, 1119514u, 1134743u,
    1149942u, 1165109u, 1180245u, 1195350u, 1210423u, 1225464u, 1240472u, 1255448u,
    1270391u, 1285301u, 1300177u, 1315020u, 1329828u, 1344603u, 1359342u, 1374047u,
    1388718u, 1403353u, 1417952u, 1432516u, 1447044u, 1461536u, 1475992u, 1490411u,
    1504793u, 1519139u, 1533447u, 1547719u, 1561952u, 1576148u, 1590307u, 1604427u,
    1618509u, 1632553u, 1646558u, 1660525u, 1674453u, 1688342u, 1702192u, 1716003u,
    1729775u, 1743507u, 1757199u, 1770852u, 1784465u, 1798038u, 1811571u, 1825064u,
    1838517u, 1851929u, 1865301u, 1878632u, 1891923u, 1905173u, 1918383u, 1931551u,
    1944679u, 1957766u, 1970811u, 1983816u, 1996779u, 2009702u, 2022583u, 2035423u,
    2048221u, 2060978u, 2073694u, 2086368u, 2099001u, 2111592u, 2124142u, 2136650u,
    2149117u, 2161542u, 2173926u, 2186268u, 2198569u, 2210828u, 2223045u, 2235221u,
    2247355u, 2259448u, 2271499u, 2283509u, 2295477u, 2307404u, 2319289u, 2331133u,
    2342935u, 2354696u, 2366416u, 2378095u, 2389732u, 2401328u, 2412883u, 2424396u,
    2435869u, 2447300u, 2458691u, 2470040u, 2481349u, 2492617u, 2503844u, 2515030u,
    2526176u, 2537281u, 2548346u, 2559370u, 2570354u, 2581298u, 2592201u, 2603064u,
    2613887u, 2624671u, 2635414u, 2646117u, 2656781u, 2667405u, 2677989u, 2688534u,
    2699039u, 2709505u, 2719932u, 2730320u, 2740669u, 2750978u, 2761249u, 2771481u,
    2781675u, 2791830u, 2801946u, 2812024u, 2822064u, 2832066u, 2842030u, 2851955u,
    2861843u, 2871693u, 2881506u, 2891281u, 2901018u, 2910718u, 2920381u, 2930007u,
    2939596u, 2949149u, 2958664u, 2968143u, 2977585u, 2986991u, 2996361u, 3005694u,
    3014992u, 3024253u, 3033479u, 3042669u, 3051823u, 3060942u, 3070026u, 3079074u,
    3088087u, 3097066u, 3106009u, 3114918u, 3123792u, 3132632u, 3141437u, 3150208u,
    3158945u, 3167648u, 3176318u, 3184953u, 3193555u, 3202123u, 3210658u, 3219159u,
    3227628u, 3236064u, 3244466u, 3252836u, 3261173u, 3269478u, 3277750u, 3285991u,
    3294199u
};

QM_INLINE float from_bits(uint32_t bits)
{
    FloatBits v;
    v.u = bits;
    return v.f;
}

/* 0 <= value < 2^24。将最高有效位移到第 23 位，指数补偿 Q22 缩放。 */
QM_INLINE uint32_t q22_bits(uint32_t value)
{
    uint32_t shift;
    if (value == 0u) return 0u;
    shift = QM_CLZ(value) - 8u;
    return ((128u - shift) << 23) | ((value << shift) & FRAC_MASK);
}

/* p 为 8 位索引加 16 位小数，右端点单独取值。两表最大段差为 25736。 */
QM_INLINE uint32_t interpolate(const uint32_t *table, uint32_t p)
{
    uint32_t i = p >> 16;
    uint32_t a, delta;
    if (i == 256u) return table[256];
    a = table[i];
    delta = table[i + 1u] - a;
    return a + ((delta * (p & 0xffffu) + 32768u) >> 16);
}

/* 2^-10 <= |x| < 256。有效数字乘以 round(2^32 * 2/π)。
   右移 24..41 位，分开处理高低字，避免 ARMCC -O0 调用 64 位移位库。 */
QM_INLINE uint32_t phase(uint32_t mag)
{
    uint32_t m = (mag & FRAC_MASK) | HIDDEN_BIT;
    uint64_t product = (uint64_t)m * 0xa2f9836eu;
    uint32_t hi = (uint32_t)(product >> 32);
    uint32_t shift = 158u - (mag >> 23);
    if (shift >= 32u) return hi >> (shift - 32u);
    return (hi << (32u - shift)) | ((uint32_t)product >> shift);
}

/* 只读低 26 位。第二、四象限镜像，后半圈改变符号。 */
QM_INLINE uint32_t sine_bits(uint32_t p)
{
    uint32_t offset = p & (QUARTER - 1u);
    if (p & QUARTER) offset = QUARTER - offset;
    return q22_bits(interpolate(sin_q22, offset)) | ((p & (2u * QUARTER)) << 6);
}

float qsin(float x)
{
    FloatBits v;
    uint32_t mag;
    v.f = x;
    mag = v.u & ~SIGN_BIT;
    if (mag < SMALL_BITS) return x;
    if (mag >= INF_BITS) return from_bits(NAN_BITS);
    if (mag >= LARGE_BITS) return sinf(x);
    return from_bits(sine_bits(phase(mag)) ^ (v.u & SIGN_BIT));
}

float qcos(float x)
{
    FloatBits v;
    v.f = x;
    v.u &= ~SIGN_BIT;
    if (v.u < SMALL_BITS) return 1.0f;
    if (v.u >= INF_BITS) return from_bits(NAN_BITS);
    if (v.u >= LARGE_BITS) return cosf(x);
    return from_bits(sine_bits(phase(v.u) + QUARTER));
}

float qtan(float x)
{
    FloatBits v;
    uint32_t mag, p, c, s;
    v.f = x;
    mag = v.u & ~SIGN_BIT;
    if (mag < SMALL_BITS) return x;
    if (mag >= INF_BITS) return from_bits(NAN_BITS);
    if (mag >= LARGE_BITS) return tanf(x);
    p = phase(mag);
    c = sine_bits(p + QUARTER);
    /* |cos| < 1/16 时相位量化会放大误差，必须用原始 x 判断极点两侧。 */
    if ((c & ~SIGN_BIT) < 0x3d800000u) return tanf(x);
    s = sine_bits(p) ^ (v.u & SIGN_BIT);
    return from_bits(s) / from_bits(c);
}

/* 极小比值或次正规输入。先把两个正数的有效数字归一到 [1,2)，
   只对正规数做除法，再恢复指数，避免软浮点把次正规输入当成零。 */
static uint32_t scaled_ratio(uint32_t lo, uint32_t hi)
{
    int e_lo = (int)(lo >> 23);
    int e_hi = (int)(hi >> 23);
    FloatBits r;
    int e;
    uint32_t shift, m, half;
    if (e_lo == 0) {
        shift = QM_CLZ(lo) - 8u;
        lo <<= shift;
        e_lo = 1 - (int)shift;
    }
    if (e_hi == 0) {
        shift = QM_CLZ(hi) - 8u;
        hi <<= shift;
        e_hi = 1 - (int)shift;
    }
    r.f = from_bits(ONE_BITS | (lo & FRAC_MASK)) /
          from_bits(ONE_BITS | (hi & FRAC_MASK));
    e = (int)(r.u >> 23) + e_lo - e_hi;
    if (e > 0) return ((uint32_t)e << 23) | (r.u & FRAC_MASK);
    if (e < -23) return 0u;

    /* 次正规结果右移 1..24 位，恰好半步时舍入到偶数。 */
    shift = (uint32_t)(1 - e);
    m = (r.u & FRAC_MASK) | HIDDEN_BIT;
    half = 1u << (shift - 1u);
    return (m + half - 1u + ((m >> shift) & 1u)) >> shift;
}

float qatan2(float y, float x)
{
    FloatBits vx, vy, ratio;
    uint32_t ax, ay, sx, sy, lo, hi, e, p, angle;
    vx.f = x;
    vy.f = y;
    ax = vx.u & ~SIGN_BIT;
    ay = vy.u & ~SIGN_BIT;
    sx = vx.u & SIGN_BIT;
    sy = vy.u & SIGN_BIT;

    if (ax > INF_BITS || ay > INF_BITS) return from_bits(NAN_BITS);
    if (ax == INF_BITS && ay == INF_BITS) {
        /* π/4 或 3π/4 */
        return from_bits(sy | (sx ? 0x4016cbe4u : 0x3f490fdbu));
    }
    if (ay == 0u || ax == INF_BITS) return from_bits(sy | (sx ? PI_BITS : 0u));
    if (ax == 0u || ay == INF_BITS) return from_bits(sy | HALF_PI_BITS);

    if (ay > ax) {
        lo = ax;
        hi = ay;
    } else {
        lo = ay;
        hi = ax;
    }
    if (hi == ONE_BITS) {
        ratio.u = lo;
    } else if (lo < HIDDEN_BIT || (hi >> 23) - (lo >> 23) >= 126u) {
        ratio.u = scaled_ratio(lo, hi);
    } else {
        ratio.f = from_bits(lo) / from_bits(hi);
    }

    /* 正 x 轴附近直接保留小比值，避免查表时量化为零。 */
    if (ratio.u < SMALL_BITS && ay <= ax && !sx) return from_bits(sy | ratio.u);
    e = ratio.u >> 23;
    p = e < 103u ? 0u : (((ratio.u & FRAC_MASK) | HIDDEN_BIT) << 1) >> (127u - e);
    angle = interpolate(atan_q22, p);
    if (ay > ax) angle = 6588397u - angle;  /* Q22 的 π/2 */
    if (sx) angle = 13176795u - angle;      /* Q22 的 π */
    return from_bits(sy | q22_bits(angle));
}

float qatan(float x)
{
    return qatan2(x, 1.0f);
}

float qasin(float x)
{
    FloatBits t;
    t.f = x;
    t.u &= ~SIGN_BIT;
    if (t.u > ONE_BITS) return from_bits(NAN_BITS);
    if (t.u < SMALL_BITS) return x;
    /* 端点附近先计算 1-|x|，避免平方后再相减损失有效数字。 */
    return qatan2(x, sqrtf((1.0f - t.f) * (1.0f + t.f)));
}

float qacos(float x)
{
    FloatBits t;
    t.f = x;
    t.u &= ~SIGN_BIT;
    if (t.u > ONE_BITS) return from_bits(NAN_BITS);
    if (t.u < 0x33000000u) return from_bits(HALF_PI_BITS); /* |x| < 2^-25 */
    return qatan2(sqrtf((1.0f - t.f) * (1.0f + t.f)), x);
}
