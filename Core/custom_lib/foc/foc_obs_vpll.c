/**
 * @file    foc_obs_vpll.c
 * @brief   观测器实现 A：电压模型反电势 + 归一化 PLL（含频率前馈）
 *
 * 原理（静止 αβ 坐标系，表贴式 PMSM）：
 *     Eα = Vα - R·Iα - L·dIα/dt
 *     Eβ = Vβ - R·Iβ - L·dIβ/dt
 *
 * 本机相电感 ~20µH，在 ≤100Hz 电频率下 L·di/dt 占比只有约 1.4%，直接忽略：
 *     Eα ≈ Vα - R·Iα
 *     Eβ ≈ Vβ - R·Iβ
 *
 * 低通滤开关噪声后，用 PLL 从 (Eα,Eβ) 提取角度：
 *     ε  = -Eα·cosθ̂ - Eβ·sinθ̂ = |E|·sin(θ - θ̂)
 *     ω̂  = ω_ff + Kp·εn + ∫Ki·εn dt      （εn = ε/|E|，与转速无关）
 *     θ̂ += ω̂·Ts
 *
 * 关键：ω_ff 频率前馈必须存在。PLL 带宽只有 ~12Hz，而 50Hz 电频率 = 314rad/s，
 * 从 ω̂=0 起步超出捕获范围，相位误差长期饱和、积分正负抵消，θ̂/ω̂ 永远爬不起来。
 *
 * 本文件只实现算法，对外接口统一在 foc_obs.c 分发（见 foc_obs_ops_t）。
 */

#include "foc_obs.h"
#include "foc_obs_angle.h"   /* 只为切换瞬态诊断导出 g_obs_eps_n / g_obs_emf_v */
#include "arm_math.h"
#include "foc_fastmath.h"   /* CORDIC 硬件 atan2 / sqrt */
#include <math.h>            /* atan2f —— 已不用，保留兼容 */

#define OBS_TWO_PI          6.283185307f

/* 中断周期：与 foc.h 的 FOC_ISR_PERIOD_US 保持一致（20kHz -> 50us） */
#define OBS_TS              50.0e-6f

/* 电角速度上下限：5000 rad/s ≈ 800Hz 电频率，够用了 */
#define OBS_OMEGA_MAX       5000.0f

/* PLL 参数：自然频率 ~12Hz、阻尼 0.6
 *   Kp = 2·ζ·ωn = 80
 *   Ki = ωn²     = 6400
 * 之前 450/98000（ωn≈313 rad/s）在 20kHz 下完全失控：
 * 归一化误差 ±1 时 ω̂ 直接跳到 ±450 rad/s，而实际只有 ~29 rad/s。
 * 这也说明：归一化误差的 PLL 增益必须按“能表达的最大转速”来定，
 * 不能按理论带宽算。 */
#define OBS_PLL_KP          80.0f
#define OBS_PLL_KI          6400.0f

/* 反电势低通系数：20kHz 下 alpha=0.15 → 截止 ≈550Hz，
 * 对 50Hz 反电势的相位滞后只有 5°，可以不做相位补偿 */
#define OBS_EMF_LPF         0.15f

/* 锁定判定 */
#define OBS_LOCK_SIN_MAX    0.25f     /* |sin(θ-θ̂)| 小于此值算相位对齐 */
#define OBS_LOCK_CYCLES     2000U     /* 连续 2000 个周期(50ms)才认为锁定 */

/* ------------------------------------------------------------------ */
/* 相电阻：万用表实测 U-V 线间 0.12Ω → 相电阻 0.06Ω。
 * （早期用 VD 0.05/Id 反推得 0.0394Ω，那是因为当时电流标度偏大 1.52 倍；
 *   修正 FOC_CS_SENSOR_V_PER_A=0.1 之后，0.05V / 0.833A = 0.060Ω，与万用表一致。） */
#define OBS_R_DEFAULT       0.06f
#define OBS_L_DEFAULT       20.0e-6f

static float    s_R      = OBS_R_DEFAULT;   /* 相电阻 [Ω] */
static float    s_L      = OBS_L_DEFAULT;   /* 相电感 [H]（预留） */

static float    s_Ea     = 0.0f;
static float    s_Eb     = 0.0f;
static float    s_theta  = 0.0f;
static float    s_omega  = 0.0f;
static float    s_intg   = 0.0f;
static float    s_emf    = 0.0f;

/* 频率前馈 [rad/s]：由 I/f 的指令电角速度提供。
 * PLL 带宽只有 ~12Hz，而 50Hz 电频率 = 314 rad/s —— 从 ω̂=0 起步根本捕获不到，
 * 相位误差一直饱和在 ±1、积分正负抵消，ω̂ 永远爬不起来（实测就是 theta/omega 卡在 0）。
 * 加上前馈后，PLL 只在指令频率附近做微调，捕获范围变成“带宽”而不是“绝对频率”。 */
static float    s_omega_ff = 0.0f;

static uint16_t s_ok_cnt  = 0U;
static uint16_t s_bad_cnt = 0U;
static uint8_t  s_locked  = 0U;

/* ===== 反电势过零法测「真实」电频率 =====
 * 完全不依赖模型：只看 Eα 在静止坐标系里过零多少次。
 * 转子转一圈（电角度 360°）Eα 过两次零，所以 f = 过零数 / 2 / 时间。
 * 好处：就算 R 估错、就算 V 算错，只要转子真在转，这个数就是真的。 */
static uint32_t s_zc_cnt   = 0U;
static uint32_t s_zc_ticks = 0U;
static uint8_t  s_zc_last  = 0U;      /* 0 = 未建立, 1 = Eα>0, 2 = Eα<0 */
static float    s_emf_hz   = 0.0f;

/* 直接角度测量的状态 */
static float    s_th_prev   = 0.0f;    /* 上一拍实测角（用于微分） */
static uint8_t  s_has_meas  = 0U;      /* 0 = 尚未捕获到实测角 */

#define OBS_ZC_WIN_TICKS  10000U      /* 500ms @ 20kHz -> 1Hz 分辨率 */
#define OBS_ZC_MIN_EMF    0.020f     /* 幅值小于 20mV 不计数（纯噪声） */

/* ===== 直接角度测量（取代积分型 PLL） =====
 * 原结构：ω̂ = ff + Kp·ε + ∫Ki·ε，θ̂ = ∫ω̂
 * 致命问题：积分器自己产生频率，而 ε=0 有两个解（θ̂ = θ 或 θ+π）。
 * 一旦落在 θ+π 这个不稳定平衡点上，ε 会越来越正 → ω̂ 越来越大 → 正反馈自激。
 * 实测：无感 300ms 内 ω̂ 从 942 升到 1620rad/s，而 |E| 从 526mV 塌到 131mV，
 * 同时 IqRef 已经给到 -5000mA 满力刹车也压不住 —— 因为反馈量是观测器自己编的。
 *
 * 新结构：
 *   θ_meas = atan2(Eβ, Eα) - π/2        （E 领先转子 90°）
 *   θ̂     += K·wrap(θ_meas - θ̂)        （一阶跟踪，无积分器）
 *   ω̂      = LPF(dθ_meas/dt)            （微分 + 低通，频率是被“测”出来的）
 * θ̂ 永远跟着实测角度走，**从原理上不可能自激跑飞**。 */
#define OBS_PI            3.1415927f
#define OBS_HALF_PI       1.5707963f
#define OBS_ANGLE_K       0.20f      /* 一阶跟踪系数 */
#define OBS_OMEGA_LPF     0.02f      /* 角速度低通，tau ≈ 2.5ms */

/* ------------------------------------------------------------------ */
/* ------------------------------------------------------------------ */
/* 前置声明（vpll_init 里会调用 vpll_reset） */
static void  vpll_init(void);
static void  vpll_reset(float theta0);

static void vpll_init(void)
{
    vpll_reset(0.0f);
    s_R = OBS_R_DEFAULT;
    s_L = OBS_L_DEFAULT;
}

static void vpll_reset(float theta0)
{
    s_Ea    = 0.0f;
    s_Eb    = 0.0f;
    s_theta = theta0;
    s_omega = 0.0f;
    s_intg  = 0.0f;
    s_emf   = 0.0f;
    s_ok_cnt  = 0U;
    s_bad_cnt = 0U;
    s_locked  = 0U;

    s_zc_cnt   = 0U;
    s_zc_ticks = 0U;
    s_zc_last  = 0U;
    s_emf_hz   = 0.0f;

    s_th_prev  = theta0;
    s_has_meas = 0U;
}

static void vpll_set_omega_ff(float w)
{
    if (w >  OBS_OMEGA_MAX) w =  OBS_OMEGA_MAX;
    if (w < -OBS_OMEGA_MAX) w = -OBS_OMEGA_MAX;
    s_omega_ff = w;
}

static void vpll_set_rl(float R, float L)
{
    if (R > 0.001f) { s_R = R; }
    if (L > 1.0e-6f) { s_L = L; }
}

/* ------------------------------------------------------------------ */
static void vpll_update(float V_a, float V_b, float I_a, float I_b)
{
    /* 1) 反电势（电压模型，忽略 L·di/dt） */
    const float Ea_raw = V_a - s_R * I_a;
    const float Eb_raw = V_b - s_R * I_b;

    /* 2) 低通，滤掉 PWM 开关噪声 */
    s_Ea += OBS_EMF_LPF * (Ea_raw - s_Ea);
    s_Eb += OBS_EMF_LPF * (Eb_raw - s_Eb);

    /* 3) 反电势幅值 */
    float emf = FM_Mag2(s_Ea, s_Eb);
    s_emf = emf;

    /* 4) 直接测角与测速（不再用积分型 PLL） */
    float eps_n = 0.0f;

    if (emf > FOC_OBS_EMF_MIN)
    {
        /* E 向量角，减去 90° 得到转子角 */
        float th_m = FM_Atan2(s_Eb, s_Ea) - OBS_HALF_PI;
        float d;

        while (th_m >= OBS_TWO_PI) { th_m -= OBS_TWO_PI; }
        while (th_m <  0.0f)       { th_m += OBS_TWO_PI; }

        if (s_has_meas == 0U)
        {
            s_theta    = th_m;      /* 首次捕获：直接对齐 */
            s_th_prev  = th_m;
            s_has_meas = 1U;
        }

        /* 一阶相位跟踪 + 转速前馈。
         * 只靠 K*d 跟踪旋转量会有稳态滞后 ω·Ts·(1-K)/K：
         * 150Hz 下 K=0.08 时滞后 0.54rad，导致 eps_n 恒大于锁定阀值。
         * 加上 ω̂·Ts 的预测项后稳态误差接近 0。 */
        d = th_m - s_theta;
        while (d >  OBS_PI) { d -= OBS_TWO_PI; }
        while (d < -OBS_PI) { d += OBS_TWO_PI; }

        s_theta += (s_omega * OBS_TS) + (OBS_ANGLE_K * d);
        if (s_theta >= OBS_TWO_PI) { s_theta -= OBS_TWO_PI; }
        if (s_theta <  0.0f)       { s_theta += OBS_TWO_PI; }

        /* 频率 = 实测角的微分 + 低通（被测量，不是积分出来的） */
        {
            float dth_m = th_m - s_th_prev;
            while (dth_m >  OBS_PI) { dth_m -= OBS_TWO_PI; }
            while (dth_m < -OBS_PI) { dth_m += OBS_TWO_PI; }
            s_th_prev = th_m;

            s_omega += OBS_OMEGA_LPF * ((dth_m / OBS_TS) - s_omega);
            if (s_omega >  OBS_OMEGA_MAX) { s_omega =  OBS_OMEGA_MAX; }
            if (s_omega < -OBS_OMEGA_MAX) { s_omega = -OBS_OMEGA_MAX; }
        }

        /* eps_n ≈ sin(d)，幅值限制在 ±1，供锁定判据使用 */
        eps_n = d * 0.6366198f;               /* 2/π */
        if (eps_n >  1.0f) { eps_n =  1.0f; }
        if (eps_n < -1.0f) { eps_n = -1.0f; }
    }
    else
    {
        /* 反电势太小：没有可信测量，频率用前馈、角度自由推进 */
        s_omega = s_omega_ff;
        s_theta += s_omega * OBS_TS;
        while (s_theta >= OBS_TWO_PI) { s_theta -= OBS_TWO_PI; }
        while (s_theta <  0.0f)       { s_theta += OBS_TWO_PI; }

        s_has_meas = 0U;        /* 下次有信号时重新捕获 */
        s_th_prev  = s_theta;
    }

    /* 诊断用（切换瞬态轨迹），不影响控制 */
    g_obs_eps_n = eps_n;
    g_obs_emf_v = emf;

    /* 4.5) 过零法测真实电频率（与模型无关，转子不转就是 0） */
    if ((emf > OBS_ZC_MIN_EMF) || (s_Eb > OBS_ZC_MIN_EMF) || (s_Eb < -OBS_ZC_MIN_EMF))
    {
        const uint8_t sign = (s_Ea > 0.0f) ? 1U : 2U;
        if ((s_zc_last != 0U) && (sign != s_zc_last))
        {
            s_zc_cnt++;
        }
        s_zc_last = sign;
    }
    else
    {
        s_zc_last = 0U;
    }

    if (++s_zc_ticks >= OBS_ZC_WIN_TICKS)
    {
        /* 500ms 窗口内的过零数 / 2 / 0.5s */
        s_emf_hz   = ((float)s_zc_cnt * 0.5f) / 0.5f;
        s_zc_cnt   = 0U;
        s_zc_ticks = 0U;
    }

    /* 5) 锁定判断
     * 关键修正：不能只看反电势「幅值」！
     * 反电势幅值 = |V - R·I|，当电流很大（或 R 估错）时，-R·I 这个直流分量
     * 自己就能超过阈值，此时转子根本没转，却会被误判成"已锁定"。
     * 实测踩坑：Id=18A 时 |V-R·I| = 1.1V，locked=1、自动切无感，直接炸电流。
     * 所以必须同时要求「过零法测到的真实电频率 > 2Hz」。 */
    const uint8_t emf_ok = ((emf > FOC_OBS_EMF_MIN) && (s_emf_hz > 5.0f)) ? 1U : 0U;
    const uint8_t phase_ok = ((eps_n < OBS_LOCK_SIN_MAX) &&
                              (eps_n > -OBS_LOCK_SIN_MAX)) ? 1U : 0U;

    if ((emf_ok != 0U) && (phase_ok != 0U))
    {
        if (s_ok_cnt < 60000U) { s_ok_cnt++; }
        s_bad_cnt = 0U;
    }
    else
    {
        if (s_bad_cnt < 60000U) { s_bad_cnt++; }
        s_ok_cnt = 0U;
    }

    s_locked = (s_ok_cnt >= OBS_LOCK_CYCLES) ? 1U : 0U;
}

/* ------------------------------------------------------------------ */
static float   vpll_get_theta(void)  { return s_theta; }
static float   vpll_get_omega(void)  { return s_omega; }
static float   vpll_get_emf(void)    { return s_emf;   }
static float   vpll_get_emf_hz(void) { return s_emf_hz; }
static uint8_t vpll_is_locked(void)  { return s_locked; }

/* ------------------------------------------------------------------ */
/* 注册到分发层：名字显示在 STATUS 里，方便确认当前用的哪个观测器 */
const foc_obs_ops_t FOC_OBS_OPS_VPLL =
{
    .name         = "VPLL",
    .init         = vpll_init,
    .reset        = vpll_reset,
    .update       = vpll_update,
    .set_rl       = vpll_set_rl,
    .set_omega_ff = vpll_set_omega_ff,
    .get_theta    = vpll_get_theta,
    .get_omega    = vpll_get_omega,
    .get_emf      = vpll_get_emf,
    .get_emf_hz   = vpll_get_emf_hz,
    .is_locked    = vpll_is_locked,
};
