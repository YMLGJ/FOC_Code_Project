/**
 * @file    foc_fastmath.c
 * @brief   CORDIC 硬件三角函数实现。
 */

#include "foc_fastmath.h"
#include "stm32g4xx_hal.h"
#include "arm_math.h"
#include <math.h>
#include <stdio.h>

/* ------------------------------------------------------------------ */
/* 常量                                                                */
/* ------------------------------------------------------------------ */
#define FM_PI           3.14159265358979f
#define FM_TWO_PI       6.28318530717959f
#define FM_1_OVER_PI    0.31830988618379f
#define FM_Q31_SCALE    2147483648.0f          /* 2^31            */
#define FM_Q31_TO_F     4.65661287307739e-10f  /* 1 / 2^31        */

/* CORDIC 迭代次数字段：1 cycle = 4 次迭代 → 6 cycles = 24 次 = q1.31 满精度
 * （ST 官方例程注释：CORDIC_PRECISION_6CYCLES = max precision for q1.31）*/
#define FM_PRECISION    6u

/*
 * CSR 组装：
 *   FUNC[3:0]       0=cosine 1=sine 2=phase 3=modulus ...
 *   PRECISION[7:4]  6
 *   SCALE[10:8]     0
 *   NRES  bit19     0 → 1 个结果，1 → 2 个结果
 *   NARGS bit20     0 → 1 个入参，1 → 2 个入参
 *   RESSIZE/ARGSIZE 0 → 32bit
 *
 * 关键：cosine 函数实际是「把模长为 m 的向量旋转 θ」→ (m·cosθ, m·sinθ)，
 * 所以它需要**两个入参**：角度 + 模长。
 * 坑（实测踩过）：如果只写 1 个入参，CORDIC 会用**上一次运算残留**在第二个
 * 参数寄存器里的值当模长。我们先跑过 atan2(y=-5,x=-2)，残留 -0.999，
 * 结果 cos(0) 输出 -0.999 —— 既错符号又错幅值。
 * 因此这里必须显式写模长 = 1。
 */
#define FM_CSR_SINCOS   (0u | (FM_PRECISION << 4) | CORDIC_CSR_NRES | CORDIC_CSR_NARGS)
#define FM_CSR_ATAN2    (CORDIC_CSR_FUNC_1 | (FM_PRECISION << 4) | CORDIC_CSR_NARGS)

/* q1.31 下能表示的最大正值 ≈ 0.9999999995，用来当模长 1 */
#define FM_Q31_ONE      0x7FFFFFFF

/* ------------------------------------------------------------------ */
/* 底层访问                                                            */
/* ------------------------------------------------------------------ */

/** 等待结果并读出。带超时兜底：万一 CORDIC 没时钟也不会把 ISR 挂死。 */
static inline int32_t fm_cordic_read(void)
{
    uint32_t guard = 128u;

    while ((CORDIC->CSR & CORDIC_CSR_RRDY) == 0u)
    {
        if (--guard == 0u)
        {
            return 0;           /* 超时：返回 0，宁可精度差也不能卡中断 */
        }
    }
    return (int32_t)CORDIC->RDATA;
}

/* ------------------------------------------------------------------ */
/* 公共接口                                                            */
/* ------------------------------------------------------------------ */
void FM_Init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_CORDICEN;
    (void)RCC->AHB1ENR;         /* 读回一次，保证时钟已生效再写寄存器 */
}

void FM_SinCos(float theta, float *s, float *c)
{
    float a;

    /* 折到 [-π, π)：CORDIC 的输入角定义域就是这里 */
    while (theta >=  FM_PI) { theta -= FM_TWO_PI; }
    while (theta <  -FM_PI) { theta += FM_TWO_PI; }

    a = theta * FM_1_OVER_PI;               /* ∈ [-1, 1) */
    if (a >  0.9999999f) { a =  0.9999999f; }
    if (a < -1.0f)       { a = -1.0f;       }

    CORDIC->CSR   = FM_CSR_SINCOS;
    CORDIC->WDATA = (int32_t)(a * FM_Q31_SCALE);
    CORDIC->WDATA = FM_Q31_ONE;             /* 模长必须显式写 1，见上面注释 */

    {
        const int32_t cq = fm_cordic_read();   /* 第一个读出：cos */
        const int32_t sq = fm_cordic_read();   /* 第二个读出：sin */

        if (c != NULL) { *c = (float)cq * FM_Q31_TO_F; }
        if (s != NULL) { *s = (float)sq * FM_Q31_TO_F; }
    }
}

float FM_Atan2(float y, float x)
{
    float ax = (x < 0.0f) ? -x : x;
    float ay = (y < 0.0f) ? -y : y;
    float m  = (ax > ay) ? ax : ay;

    if (m == 0.0f)
    {
        return 0.0f;
    }

    /* CORDIC 要求 |x|,|y| <= 1。atan2 对整体缩放不变，
       所以两个分量乘同一个系数即可，角度不受影响。 */
    if (m > 0.999f)
    {
        const float k = 0.999f / m;
        x *= k;
        y *= k;
    }

    CORDIC->CSR   = FM_CSR_ATAN2;
    CORDIC->WDATA = (int32_t)(x * FM_Q31_SCALE);
    CORDIC->WDATA = (int32_t)(y * FM_Q31_SCALE);

    /* 输出是 angle/π 的 q1.31 */
    return (float)fm_cordic_read() * FM_Q31_TO_F * FM_PI;
}

float FM_Mag2(float x, float y)
{
    float r = 0.0f;

    /* M4F 的 VSQRT 是单周期启动、14 周期的硬件指令，
       比 CORDIC modulus（还要做量程缩放）更省事。 */
    arm_sqrt_f32(x * x + y * y, &r);
    return r;
}

/* ------------------------------------------------------------------ */
/* 自检：串口命令 CORDIC 调用，电机必须处于停止状态                     */
/* 期望值与 ST 官方 CORDIC 例程一致，用于确认：                        */
/*   1) 函数编码是否正确   2) atan2 的 x/y 写入顺序是否正确           */
/* ------------------------------------------------------------------ */
void FM_SelfTest(void)
{
    static const struct
    {
        float th;
        float s;
        float c;
    } sc[] =
    {
        { 0.0f,        0.0f,       1.0f      },
        { 0.7f,        0.6442177f, 0.7648422f},
        { 1.5707963f,  1.0f,       0.0f      },
        { -2.0f,      -0.9092974f,-0.4161468f},
        { 3.0f,        0.1411200f,-0.9899925f}
    };

    static const struct
    {
        float y, x, ang;
    } at[] =
    {
        { 1.0f,  1.0f,  0.7853982f },
        { 1.0f,  0.0f,  1.5707963f },
        { 0.0f,  1.0f,  0.0f       },
        {-1.0f,  1.0f, -0.7853982f },
        { 3.0f,  4.0f,  0.6435011f },   /* 故意 |arg|>1，验证自动缩放 */
        {-5.0f, -2.0f, -1.9513027f }
    };

    unsigned i;

    printf("--- CORDIC selftest ---\r\n");

    for (i = 0u; i < (sizeof(sc) / sizeof(sc[0])); i++)
    {
        float s = 0.0f, c = 0.0f;

        FM_SinCos(sc[i].th, &s, &c);
        printf("th=%d mrad  sin=%d/%d  cos=%d/%d\r\n",
               (int)(sc[i].th * 1000.0f),
               (int)(s * 100000.0f), (int)(sc[i].s * 100000.0f),
               (int)(c * 100000.0f), (int)(sc[i].c * 100000.0f));
    }

    for (i = 0u; i < (sizeof(at) / sizeof(at[0])); i++)
    {
        const float a = FM_Atan2(at[i].y, at[i].x);
        printf("atan2(%d,%d)=%d mrad  ref=%d mrad\r\n",
               (int)(at[i].y * 1000.0f), (int)(at[i].x * 1000.0f),
               (int)(a * 1000.0f), (int)(at[i].ang * 1000.0f));
    }

    printf("mag2(3,4)=%d mV (ref 5000)\r\n",
           (int)(FM_Mag2(3.0f, 4.0f) * 1000.0f));
    printf("--- end ---\r\n");
}
