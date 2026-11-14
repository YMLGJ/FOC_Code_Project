/**
 * @file    foc_obs_flux.c
 * @brief   观测器实现 D：磁链观测器（纯积分 + 直流偏置补偿）
 *
 * ============================ 为什么要有这一个 ============================
 * 电压模型反电势法（foc_obs_vpll.c）用的是代数式：
 *     Eα = Vα - R·Iα
 * 它的致命弱点是：V 的任何误差都**一比一**进到 E 里。
 * 本机实测：150Hz/3A 时 |E| ≈ 0.55V，而死区误差就有 0.23V，占比 40%，
 * 相位必然全错。实测无感闭环时 Iq 给到 -5000mA 满力刹车，ω̂ 反而单调
 * 爬到 5000rad/s 限幅，Id 最后爆到 +20A —— 就是这个原因。
 *
 * 磁链法把同一个 E 做**积分**再取角度：
 *     λ_α = ∫(V_α - R·I_α) dt
 *     λ_β = ∫(V_β - R·I_β) dt
 *     θ   = atan2(λ_β, λ_α)          ← 磁链方向就是转子 d 轴，直接是转角
 * 积分对高频噪声是低通，对“幅值型”误差的敏感度也低得多：
 * 同样 0.23V 的误差，在反电势法里是 40% 的相位错误，
 * 在磁链法里只是磁链矢量上的一个小偏置，相位影响降到百分之几。
 *
 * ============================ 纯积分会漂移 ============================
 * 真·纯积分会把输入里任何一点直流积成斜坡（ADC 零漂、R 估偏、
 * 电流传感器残余偏置都算），几秒后磁链就跑到天上去了。工程上两种处理：
 *
 *   (a) 损失积分器（本文件采用）：
 *         λ += (E - ωc·λ)·Ts
 *       等价于截止频率 ωc 的一阶低通。稳定、不会漂，
 *       代价是在 ω 处引入相位滞后 atan(ωc/ω) 和幅值衰减 ω/√(ω²+ωc²)。
 *       取 ωc = 40 rad/s 时：150Hz(943rad/s) 相位差 2.4°、幅值差 0.09%；
 *       60Hz(377rad/s) 相位差 6.1°、幅值差 0.6%。完全可以接受。
 *
 *   (b) 输入先高通掉直流（本文件也做了，作为 (a) 的补充）：
 *         先估出 E 的直流分量 s_Edc（一阶低通，2Hz），再减掉。
 *       这样即使存在真实的直流偏置，也不会把磁链推偏。
 *
 * ============================ 还有一个 L·I 项 ============================
 * V = R·I + L·dI/dt + dλ_m/dt，所以
 *     ∫(V - R·I)dt = L·I + λ_m
 * 也就是说积分出来的是**定子磁链**，要减掉漏感压降对应的那一份才是转子磁链：
 *     λ_r = λ_s - L·I
 * L = 20µH 时，3A 下 L·I = 60µWb，而 λ_m ≈ 580µWb，占 10%，
 * 不补的话角度会偏 5.7°（= atan(60/580)）。
 */

#include "foc_obs.h"
#include "foc_obs_angle.h"   /* 只为切换瞬态诊断导出 g_obs_eps_n / g_obs_emf_v */
#include "arm_math.h"
#include "foc_fastmath.h"   /* CORDIC 硬件 atan2 / sqrt */
#include <math.h>            /* atan2f —— 已不用，保留兼容 */

#define FLUX_TWO_PI       6.283185307f
#define FLUX_PI           3.141592654f

/* ---- 电机参数 ---- */
#define FLUX_R_DEFAULT    0.06f       /* 相电阻 [Ω]（万用表实测 U-V 0.12Ω） */
#define FLUX_L_DEFAULT    20.0e-6f    /* 相电感 [H] */

/* ---- 积分器整定（系数已按 40kHz 重新标定）---- */
#define FLUX_WC           40.0f       /* 损失积分器截止 [rad/s] */
#define FLUX_DC_K         3.15e-4f    /* 输入直流估计 ≈ 2π·2Hz·Ts（40kHz）*/
#define FLUX_OMEGA_LPF    0.01005f    /* 角速度低通，tau ≈ 2.5ms（40kHz：1-√(1-0.02)）*/
#define FLUX_ANGLE_K      0.10557f    /* 角度一阶跟踪（40kHz：1-√(1-0.20)）*/
#define FLUX_MIN          6.0e-5f     /* 磁链幅值下限 [Wb]，以下不测角（纯噪声） */
#define FLUX_OMEGA_MAX    5000.0f     /* ω̂ 限幅 [rad/s] */

/* ---- 锁定判据 ---- */
#define FLUX_LOCK_MAX     0.25f       /* |εn| 小于此值算相位对齐 */
#define FLUX_LOCK_CYCLES  2000U

/* ---- 过零测频（与 VPLL 一致：500ms 窗口，1Hz 分辨率）---- */
#define FLUX_ZC_WIN_TICKS 5000U
#define FLUX_ZC_MIN       2.0e-5f     /* 磁链幅值小于 20µWb 不计数（纯噪声） */

/* ------------------------------------------------------------------ */
static float    s_R      = FLUX_R_DEFAULT;
static float    s_L      = FLUX_L_DEFAULT;

static float    s_la     = 0.0f;      /* 定子磁链 α [Wb] */
static float    s_lb     = 0.0f;      /* 定子磁链 β [Wb] */
static float    s_Edc_a  = 0.0f;      /* Eα 的直流估计 */
static float    s_Edc_b  = 0.0f;      /* Eβ 的直流估计 */

static float    s_theta  = 0.0f;      /* 滤波后的转子角 [rad] */
static float    s_omega  = 0.0f;      /* 实测电角速度 [rad/s] */
static float    s_th_prev= 0.0f;
static uint8_t  s_has    = 0U;

static float    s_mag    = 0.0f;      /* 转子磁链幅值 [Wb] */
static float    s_emf    = 0.0f;      /* 等效反电势 ω̂·|λ| [V]，给外部阈值用 */

static float    s_omega_ff = 0.0f;

static uint16_t s_ok_cnt  = 0U;
static uint8_t  s_locked  = 0U;

static uint32_t s_zc_cnt   = 0U;
static uint32_t s_zc_ticks = 0U;
static uint8_t  s_zc_last  = 0U;
static float    s_emf_hz   = 0.0f;

/* ------------------------------------------------------------------ */
static void  flux_init(void);
static void  flux_reset(float theta0);

static void flux_init(void)
{
    flux_reset(0.0f);
    s_R = FLUX_R_DEFAULT;
    s_L = FLUX_L_DEFAULT;
}

static void flux_reset(float theta0)
{
    s_la      = 0.0f;
    s_lb      = 0.0f;
    s_Edc_a   = 0.0f;
    s_Edc_b   = 0.0f;
    s_theta   = theta0;
    s_omega   = 0.0f;
    s_th_prev = theta0;
    s_has     = 0U;
    s_mag     = 0.0f;
    s_emf     = 0.0f;
    s_ok_cnt  = 0U;
    s_locked  = 0U;
    s_zc_cnt   = 0U;
    s_zc_ticks = 0U;
    s_zc_last  = 0U;
    s_emf_hz   = 0.0f;
}

static void flux_set_omega_ff(float w)
{
    if (w >  FLUX_OMEGA_MAX) { w =  FLUX_OMEGA_MAX; }
    if (w < -FLUX_OMEGA_MAX) { w = -FLUX_OMEGA_MAX; }
    s_omega_ff = w;
}

static void flux_set_rl(float R, float L)
{
    if (R > 0.001f)  { s_R = R; }
    if (L > 1.0e-6f) { s_L = L; }
}

/* ------------------------------------------------------------------ */
static void flux_update(float V_a, float V_b, float I_a, float I_b)
{
    float eps_n = 0.0f;

    /* ---- 1) 反电势（电压模型） ---- */
    const float Ea = V_a - s_R * I_a;
    const float Eb = V_b - s_R * I_b;

    /* ---- 2) 去掉输入直流（否则纯积分会把它积成斜坡） ---- */
    s_Edc_a += FLUX_DC_K * (Ea - s_Edc_a);
    s_Edc_b += FLUX_DC_K * (Eb - s_Edc_b);

    /* ---- 3) 损失积分器：得到定子磁链 ---- */
    s_la += ((Ea - s_Edc_a) - FLUX_WC * s_la) * FOC_OBS_TS;
    s_lb += ((Eb - s_Edc_b) - FLUX_WC * s_lb) * FOC_OBS_TS;

    /* ---- 4) 减掉漏感分量 → 转子磁链；λ 的方向就是转子 d 轴 ---- */
    {
        const float lra = s_la - s_L * I_a;
        const float lrb = s_lb - s_L * I_b;

        s_mag = FM_Mag2(lra, lrb);

        if (s_mag > FLUX_MIN)
        {
            float th_m = FM_Atan2(lrb, lra);     /* 直接就是转子角，无需 ±90° */
            float d;

            while (th_m >= FLUX_TWO_PI) { th_m -= FLUX_TWO_PI; }
            while (th_m <  0.0f)        { th_m += FLUX_TWO_PI; }

            if (s_has == 0U)
            {
                s_theta   = th_m;                /* 首次捕获直接对齐 */
                s_th_prev = th_m;
                s_has     = 1U;
            }

            /* 一阶跟踪 + 转速前馈（前馈消除旋转带来的稳态滞后） */
            d = th_m - s_theta;
            while (d >  FLUX_PI) { d -= FLUX_TWO_PI; }
            while (d < -FLUX_PI) { d += FLUX_TWO_PI; }

            s_theta += (s_omega * FOC_OBS_TS) + (FLUX_ANGLE_K * d);
            if (s_theta >= FLUX_TWO_PI) { s_theta -= FLUX_TWO_PI; }
            if (s_theta <  0.0f)        { s_theta += FLUX_TWO_PI; }

            /* 频率 = 实测角度的微分 + 低通（被测出来的，不是积分出来的） */
            {
                float dth = th_m - s_th_prev;
                while (dth >  FLUX_PI) { dth -= FLUX_TWO_PI; }
                while (dth < -FLUX_PI) { dth += FLUX_TWO_PI; }
                s_th_prev = th_m;

                s_omega += FLUX_OMEGA_LPF * ((dth / FOC_OBS_TS) - s_omega);
                if (s_omega >  FLUX_OMEGA_MAX) { s_omega =  FLUX_OMEGA_MAX; }
                if (s_omega < -FLUX_OMEGA_MAX) { s_omega = -FLUX_OMEGA_MAX; }
            }

            eps_n = d * 0.6366198f;              /* ≈ sin(d) */
            if (eps_n >  1.0f) { eps_n =  1.0f; }
            if (eps_n < -1.0f) { eps_n = -1.0f; }
        }
        else
        {
            /* 磁链太小：没有可信测量，频率用前馈、角度自由推进 */
            s_omega = s_omega_ff;
            s_theta += s_omega * FOC_OBS_TS;
            if (s_theta >= FLUX_TWO_PI) { s_theta -= FLUX_TWO_PI; }
            if (s_theta <  0.0f)        { s_theta += FLUX_TWO_PI; }

            s_has     = 0U;                      /* 下次有信号重新捕获 */
            s_th_prev = s_theta;
        }

        /* ---- 5) 对外报告的"反电势"用 ω̂·|λ| ----
         * 外部（切换门限、速度环失效检测）用的是电压量纲的阈值，
         * 直接报磁链的话量纲对不上，所以换算成等效反电势。 */
        s_emf = s_omega * s_mag;
        if (s_emf < 0.0f) { s_emf = -s_emf; }

        /* ---- 6) 过零测频：看上一步的 λ_α（不做滤波，保证频率真实） ---- */
        if ((lra > FLUX_ZC_MIN) || (lra < -FLUX_ZC_MIN))
        {
            const uint8_t sign = (lra > 0.0f) ? 1U : 2U;
            if ((s_zc_last != 0U) && (sign != s_zc_last)) { s_zc_cnt++; }
            s_zc_last = sign;
        }
        else
        {
            s_zc_last = 0U;
        }
    }

    if (++s_zc_ticks >= FLUX_ZC_WIN_TICKS)
    {
        s_emf_hz   = ((float)s_zc_cnt * 0.5f) / 0.5f;   /* 500ms 窗口 */
        s_zc_cnt   = 0U;
        s_zc_ticks = 0U;
    }

    /* ---- 7) 诊断导出 ---- */
    g_obs_eps_n = eps_n;
    g_obs_emf_v = s_emf;

    /* ---- 8) 锁定判据：磁链够大 + 转速 > 5Hz + 相位误差小 ---- */
    {
        float f_hz = s_omega * 0.15915494f;
        if (f_hz < 0.0f) { f_hz = -f_hz; }

        const uint8_t mag_ok   = ((s_mag > FLUX_MIN) && (f_hz > 5.0f)) ? 1U : 0U;
        const uint8_t phase_ok = ((eps_n < FLUX_LOCK_MAX) &&
                                  (eps_n > -FLUX_LOCK_MAX)) ? 1U : 0U;

        if ((mag_ok != 0U) && (phase_ok != 0U))
        {
            if (s_ok_cnt < 60000U) { s_ok_cnt++; }
        }
        else
        {
            s_ok_cnt = 0U;
        }
        s_locked = (s_ok_cnt >= FLUX_LOCK_CYCLES) ? 1U : 0U;
    }
}

/* ------------------------------------------------------------------ */
static float   flux_get_theta(void)  { return s_theta; }
static float   flux_get_omega(void)  { return s_omega; }
static float   flux_get_emf(void)    { return s_emf;   }

/* 磁链法里 ω̂ 本身就是由角度微分得到的实测值，直接换算成 Hz。
 * 原来用 λ_α 过零计数，实测磁链矢量带直流偏置、不穿零，
 * emfHz 恒为 0 → locked 永远为 0。外部只把这个值当“转速”用，
 * 所以直接用 |ω̂|/2π 更直接也更可靠。 */
static float   flux_get_emf_hz(void)
{
    float f = s_omega * 0.15915494f;      /* 1/(2π) */
    return (f < 0.0f) ? -f : f;
}
static uint8_t flux_is_locked(void)  { return s_locked; }

/* ------------------------------------------------------------------ */
const foc_obs_ops_t FOC_OBS_OPS_FLUX =
{
    .name         = "FLUX",
    .init         = flux_init,
    .reset        = flux_reset,
    .update       = flux_update,
    .set_rl       = flux_set_rl,
    .set_omega_ff = flux_set_omega_ff,
    .get_theta    = flux_get_theta,
    .get_omega    = flux_get_omega,
    .get_emf      = flux_get_emf,
    .get_emf_hz   = flux_get_emf_hz,
    .is_locked    = flux_is_locked,
};
