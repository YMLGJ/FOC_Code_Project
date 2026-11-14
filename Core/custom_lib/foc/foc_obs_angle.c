/**
 * @file    foc_obs_angle.c
 * @brief   观测器共享的角度提取模块（归一化 PLL + 过零测速 + 锁定判据）
 */

#include "foc_obs_angle.h"
#include "foc_obs.h"        /* FOC_OBS_EMF_MIN */
#include "foc_fastmath.h"   /* CORDIC 硬件 sin/cos / sqrt */
#include "arm_math.h"

#define ANG_TWO_PI   6.283185307f

/* 诊断用：最近一次的归一化相位误差与反电势幅值。
 * 只在 DEBUG 阶段使用，用于分析“一切闭环就发散”的原因。 */
volatile float g_obs_eps_n = 0.0f;
volatile float g_obs_emf_v = 0.0f;

void FOC_OBS_AngleInit(foc_obs_angle_t *s, float theta0)
{
    if (s == NULL) { return; }

    s->theta    = theta0;
    s->omega    = 0.0f;
    s->intg     = 0.0f;
    s->omega_ff = 0.0f;
    s->emf      = 0.0f;
    s->emf_hz   = 0.0f;

    s->ok_cnt   = 0U;
    s->bad_cnt  = 0U;
    s->locked   = 0U;

    s->zc_cnt   = 0U;
    s->zc_ticks = 0U;
    s->zc_last  = 0U;
}

void FOC_OBS_AngleSetOmegaFF(foc_obs_angle_t *s, float w)
{
    if (s == NULL) { return; }

    if (w >  OBS_ANG_OMEGA_MAX) { w =  OBS_ANG_OMEGA_MAX; }
    if (w < -OBS_ANG_OMEGA_MAX) { w = -OBS_ANG_OMEGA_MAX; }
    s->omega_ff = w;
}

void FOC_OBS_AngleUpdate(foc_obs_angle_t *s, float Ea, float Eb)
{
    if (s == NULL) { return; }

    /* ---- 1) 反电势幅值 ---- */
    float emf = FM_Mag2(Ea, Eb);
    s->emf = emf;

    /* ---- 2) 相位误差 ε = -Eα·cosθ̂ - Eβ·sinθ̂ ---- */
    float c  = 0.0f;
    float sn = 0.0f;
    FM_SinCos(s->theta, &sn, &c);
    const float eps = -Ea * c - Eb * sn;

    /* 归一化后与转速无关，PI 增益不用随速度调整 */
    float eps_n = 0.0f;
    if (emf > FOC_OBS_EMF_MIN)
    {
        eps_n = eps / emf;
        if (eps_n >  1.0f) { eps_n =  1.0f; }
        if (eps_n < -1.0f) { eps_n = -1.0f; }
    }
    /* 反电势太小时 eps_n = 0，PLL 保持当前速度自由滑行 */

    g_obs_eps_n = eps_n;
    g_obs_emf_v = emf;

    /* ---- 3) PI + 频率前馈 ---- */
    s->intg += OBS_ANG_PLL_KI * eps_n * OBS_ANG_TS;
    if (s->intg >  OBS_ANG_INTG_MAX) { s->intg =  OBS_ANG_INTG_MAX; }
    if (s->intg < -OBS_ANG_INTG_MAX) { s->intg = -OBS_ANG_INTG_MAX; }

    s->omega = s->omega_ff + OBS_ANG_PLL_KP * eps_n + s->intg;
    if (s->omega >  OBS_ANG_OMEGA_MAX) { s->omega =  OBS_ANG_OMEGA_MAX; }
    if (s->omega < -OBS_ANG_OMEGA_MAX) { s->omega = -OBS_ANG_OMEGA_MAX; }

    s->theta += s->omega * OBS_ANG_TS;
    while (s->theta >= ANG_TWO_PI) { s->theta -= ANG_TWO_PI; }
    while (s->theta <  0.0f)       { s->theta += ANG_TWO_PI; }

    /* ---- 4) 过零法测真实电频率（模型无关） ----
     * 只看 Eα 过零多少次：转子转一圈电角度，Eα 过两次零。 */
    if ((Ea > OBS_ANG_ZC_MIN_EMF) || (Ea < -OBS_ANG_ZC_MIN_EMF))
    {
        const uint8_t sign = (Ea > 0.0f) ? 1U : 2U;
        if ((s->zc_last != 0U) && (sign != s->zc_last))
        {
            s->zc_cnt++;
        }
        s->zc_last = sign;
    }
    else
    {
        s->zc_last = 0U;
    }

    if (++s->zc_ticks >= OBS_ANG_ZC_WIN_TICKS)
    {
        s->emf_hz  = ((float)s->zc_cnt * 0.5f) / 0.5f;   /* 500ms 窗口 */
        s->zc_cnt   = 0U;
        s->zc_ticks = 0U;
    }

    /* ---- 5) 锁定判据（三重）----
     * 注意：只看反电势"幅值"会被 -R·I 的直流分量骗过去
     * （实测 Id=18A 时 |V-RI|=1.1V，转子没转却判成已锁定 → 电流失控）。
     * 所以必须同时要求过零法测到的真实频率 > 5Hz。 */
    const uint8_t emf_ok   = ((emf > FOC_OBS_EMF_MIN) && (s->emf_hz > 5.0f)) ? 1U : 0U;
    const uint8_t phase_ok = ((eps_n <  OBS_ANG_LOCK_SIN_MAX) &&
                              (eps_n > -OBS_ANG_LOCK_SIN_MAX)) ? 1U : 0U;

    if ((emf_ok != 0U) && (phase_ok != 0U))
    {
        if (s->ok_cnt < 60000U) { s->ok_cnt++; }
        s->bad_cnt = 0U;
    }
    else
    {
        /* 泄漏式计数：单个坏拍不清零。
         * 原本是“一坏就清零”，但 eps_n 在 20kHz 下有 ±0.1 的采样噪声，
         * 连续 2000 拍全部 OK 几乎不可能 → locked 永远振摄在 0/1。
         * 现在允许最多 1/8 的坏拍。 */
        if (s->ok_cnt > 8U) { s->ok_cnt -= 8U; }
        else                { s->ok_cnt  = 0U; }
        if (s->bad_cnt < 60000U) { s->bad_cnt++; }
    }

    s->locked = (s->ok_cnt >= OBS_ANG_LOCK_CYCLES) ? 1U : 0U;
}
