/**
 * @file    foc_obs_luen.c
 * @brief   观测器实现 B：龙伯格（Luenberger）电流观测器
 *
 * 电机在 αβ 坐标系下的电气模型：
 *     L·di/dt = V - R·i - E
 *
 * 构造电流观测器，把"实测电流与估计电流之差"线性反馈回去：
 *     L·dî/dt = V - R·î - g·(î - i)
 *
 * 误差动态：
 *     L·de/dt = -(R + g)·e + E      （e = î - i）
 * 稳态时 e 不再变化 → E = (R + g)·e，于是用
 *     Ê = (R + g)·(î - i)
 * 就能"免费"得到反电势估计，再交给共享的 PLL 提取角度。
 *
 * 相比滑模观测器：全程线性，没有 sign() 切换，**不抖振**。
 * 缺点是对 R 误差敏感（E 的准确度依赖 R）。
 *
 * ⚠️ 离散稳定条件（本项目 Ts/L = 2.5 A/V，很大）：
 *     |1 - (Ts/L)·(R + g)| < 1   →   g < 0.74 Ω
 * 取 g = 0.30 时 (Ts/L)·(R+g) = 0.9，误差每拍衰减 90%，快且不振荡。
 */

#include "foc_obs.h"
#include "foc_obs_angle.h"
#include "arm_math.h"
#include <stddef.h>

#define LUEN_R_DEFAULT    0.06f      /* 相电阻 [Ω]，万用表实测 */
#define LUEN_L_DEFAULT    20.0e-6f   /* 相电感 [H] */
#define LUEN_G_DEFAULT    0.30f      /* 电流误差反馈增益 [Ω] */
#define LUEN_EMF_LPF      0.134f     /* 反电势估计低通（40kHz：1-√(1-0.25)）*/

static float s_R = LUEN_R_DEFAULT;
static float s_L = LUEN_L_DEFAULT;
static float s_g = LUEN_G_DEFAULT;

static float s_iA = 0.0f;    /* 估计 α 轴电流 [A] */
static float s_iB = 0.0f;    /* 估计 β 轴电流 [A] */
static float s_EA = 0.0f;    /* 估计 α 轴反电势 [V]（已低通） */
static float s_EB = 0.0f;

static foc_obs_angle_t s_ang;

/* ------------------------------------------------------------------ */
static void luen_init(void)
{
    s_R  = LUEN_R_DEFAULT;
    s_L  = LUEN_L_DEFAULT;
    s_g  = LUEN_G_DEFAULT;
    s_iA = 0.0f;
    s_iB = 0.0f;
    s_EA = 0.0f;
    s_EB = 0.0f;
    FOC_OBS_AngleInit(&s_ang, 0.0f);
}

static void luen_reset(float theta0)
{
    s_iA = 0.0f;
    s_iB = 0.0f;
    s_EA = 0.0f;
    s_EB = 0.0f;
    FOC_OBS_AngleInit(&s_ang, theta0);
}

static void luen_set_rl(float R, float L)
{
    if (R > 0.001f) { s_R = R; }
    if (L > 1.0e-6f) { s_L = L; }
}

static void luen_set_omega_ff(float w)
{
    FOC_OBS_AngleSetOmegaFF(&s_ang, w);
}

static void luen_update(float V_a, float V_b, float I_a, float I_b)
{
    const float alpha = OBS_ANG_TS / s_L;      /* ≈ 2.5 A/V */
    const float ERR_K = s_R + s_g;             /* 稳态 E = (R+g)·e */

    const float eA = s_iA - I_a;
    const float eB = s_iB - I_b;

    /* 电流观测器一步欧拉积分 */
    s_iA += alpha * (V_a - s_R * s_iA - s_g * eA);
    s_iB += alpha * (V_b - s_R * s_iB - s_g * eB);

    /* 反电势估计 + 轻低通（只压 ADC 量化噪声） */
    s_EA += LUEN_EMF_LPF * (ERR_K * eA - s_EA);
    s_EB += LUEN_EMF_LPF * (ERR_K * eB - s_EB);

    FOC_OBS_AngleUpdate(&s_ang, s_EA, s_EB);
}

static float   luen_get_theta(void)  { return s_ang.theta;  }
static float   luen_get_omega(void)  { return s_ang.omega;  }
static float   luen_get_emf(void)    { return s_ang.emf;    }
static float   luen_get_emf_hz(void) { return s_ang.emf_hz; }
static uint8_t luen_is_locked(void)  { return s_ang.locked; }

/* ------------------------------------------------------------------ */
const foc_obs_ops_t FOC_OBS_OPS_LUEN =
{
    .name         = "LUEN",
    .init         = luen_init,
    .reset        = luen_reset,
    .update       = luen_update,
    .set_rl       = luen_set_rl,
    .set_omega_ff = luen_set_omega_ff,
    .get_theta    = luen_get_theta,
    .get_omega    = luen_get_omega,
    .get_emf      = luen_get_emf,
    .get_emf_hz   = luen_get_emf_hz,
    .is_locked    = luen_is_locked,
};
