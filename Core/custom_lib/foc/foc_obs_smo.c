/**
 * @file    foc_obs_smo.c
 * @brief   观测器实现 C：滑模观测器（SMO）
 *
 * 电机电气模型：L·di/dt = V - R·i - E
 *
 * 滑模电流观测器：
 *     L·dî/dt = V - R·î - z
 *     z = k · sat( (î - i) / φ )
 *
 * 当滑模面 s = î - i 收敛到 0 时，切换项 z 的"等效控制量"就等于反电势 E。
 * 所以把 z 低通滤掉滑模抖振，就得到 Ê，再交给共享 PLL 提取角度。
 *
 * 相比龙伯格：SMO 对 R 误差不敏感（R 只影响到达滑模面的速度，
 * 不影响滑模面上的等效控制量），这是它的核心优势。
 *
 * ================== 本项目的核心难点 ==================
 * 离散稳定条件（线性区，|e| < φ）：
 *     |1 - (Ts/L)·(R + k/φ)| < 1     →     k/φ < 0.74 Ω
 * 滑模存在条件：
 *     k > |E|max                      →   k > 1.4 V（100Hz 电频率时）
 *
 * 本项目 Ts/L = 50µs / 20µH = 2.5 A/V，两个条件互相矛盾：
 * 要滑动就得 k 大，k 大就必须 φ 更大才稳定，而 φ 一大就失去滑模特性、
 * 退化成线性观测器。
 *
 * 结论：**在 20 kHz / 20 µH 下，SMO 无法真正进入滑模状态**。
 * 本实现如实保留 SMO 形式，用于和龙伯格做定量对比：
 *   - 把 φ 调小 → 抖振急剧增大（omega/emf 波动可见）
 *   - 把 φ 调大 → 行为趋近龙伯格
 * 若要让 SMO 真正可用，需要提高采样率（如 40 kHz 以上并优化 ISR 开销），
 * 或换用电感更大的电机。
 * =====================================================
 */

#include "foc_obs.h"
#include "foc_obs_angle.h"
#include "arm_math.h"
#include <stddef.h>

#define SMO_R_DEFAULT     0.06f      /* 相电阻 [Ω] */
#define SMO_L_DEFAULT     20.0e-6f   /* 相电感 [H] */
#define SMO_K_DEFAULT     1.20f      /* 滑模增益 [V]，须 > |E|max */
#define SMO_PHI_DEFAULT   1.00f      /* 饱和边界层 [A]，越大越平滑 */
#define SMO_EMF_LPF       0.051f     /* 等效控制量低通（40kHz：1-√(1-0.10)）*/

static float s_R   = SMO_R_DEFAULT;
static float s_L   = SMO_L_DEFAULT;
static float s_k   = SMO_K_DEFAULT;
static float s_phi = SMO_PHI_DEFAULT;

static float s_iA = 0.0f;    /* 估计 α 轴电流 [A] */
static float s_iB = 0.0f;
static float s_EA = 0.0f;    /* 估计 α 轴反电势 [V]（z 低通后） */
static float s_EB = 0.0f;

static foc_obs_angle_t s_ang;

/* sat 边界层：代替 sign()，抖振幅度可控 */
static float smo_sat(float x)
{
    if (x >  1.0f) { return  1.0f; }
    if (x < -1.0f) { return -1.0f; }
    return x;
}

/* ------------------------------------------------------------------ */
static void smo_init(void)
{
    s_R   = SMO_R_DEFAULT;
    s_L   = SMO_L_DEFAULT;
    s_k   = SMO_K_DEFAULT;
    s_phi = SMO_PHI_DEFAULT;
    s_iA  = 0.0f;
    s_iB  = 0.0f;
    s_EA  = 0.0f;
    s_EB  = 0.0f;
    FOC_OBS_AngleInit(&s_ang, 0.0f);
}

static void smo_reset(float theta0)
{
    s_iA = 0.0f;
    s_iB = 0.0f;
    s_EA = 0.0f;
    s_EB = 0.0f;
    FOC_OBS_AngleInit(&s_ang, theta0);
}

static void smo_set_rl(float R, float L)
{
    if (R > 0.001f) { s_R = R; }
    if (L > 1.0e-6f) { s_L = L; }
}

static void smo_set_omega_ff(float w)
{
    FOC_OBS_AngleSetOmegaFF(&s_ang, w);
}

static void smo_update(float V_a, float V_b, float I_a, float I_b)
{
    const float alpha = OBS_ANG_TS / s_L;      /* ≈ 2.5 A/V */

    /* 滑模切换项（用实测电流，而不是估计电流，缩短反馈路径） */
    const float zA = s_k * smo_sat((s_iA - I_a) / s_phi);
    const float zB = s_k * smo_sat((s_iB - I_b) / s_phi);

    s_iA += alpha * (V_a - s_R * s_iA - zA);
    s_iB += alpha * (V_b - s_R * s_iB - zB);

    /* 滑模面上的等效控制量 = 反电势；低通滤掉抖振 */
    s_EA += SMO_EMF_LPF * (zA - s_EA);
    s_EB += SMO_EMF_LPF * (zB - s_EB);

    FOC_OBS_AngleUpdate(&s_ang, s_EA, s_EB);
}

static float   smo_get_theta(void)  { return s_ang.theta;  }
static float   smo_get_omega(void)  { return s_ang.omega;  }
static float   smo_get_emf(void)    { return s_ang.emf;    }
static float   smo_get_emf_hz(void) { return s_ang.emf_hz; }
static uint8_t smo_is_locked(void)  { return s_ang.locked; }

/* 仅 SMO 用：在线调整滑模增益与边界层，用于观察抖振随 φ 的变化 */
void FOC_OBS_SMO_SetParam(float k, float phi)
{
    if (k   > 0.05f) { s_k   = k;   }
    if (phi > 0.02f) { s_phi = phi; }
}

/* ------------------------------------------------------------------ */
const foc_obs_ops_t FOC_OBS_OPS_SMO =
{
    .name         = "SMO",
    .init         = smo_init,
    .reset        = smo_reset,
    .update       = smo_update,
    .set_rl       = smo_set_rl,
    .set_omega_ff = smo_set_omega_ff,
    .get_theta    = smo_get_theta,
    .get_omega    = smo_get_omega,
    .get_emf      = smo_get_emf,
    .get_emf_hz   = smo_get_emf_hz,
    .is_locked    = smo_is_locked,
};
