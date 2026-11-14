/**
 * @file    foc_obs_angle.h
 * @brief   观测器共享的角度提取模块（归一化 PLL + 过零测速 + 锁定判据）
 *
 * 各种观测器（电压模型 / 龙伯格 / 滑模）的差别只在"怎么估出 Eα、Eβ"。
 * 拿到 Eαβ 之后的工作完全一样：
 *     ε  = -Eα·cosθ̂ - Eβ·sinθ̂ = |E|·sin(θ - θ̂)
 *     ω̂  = ω_ff + Kp·εn + ∫Ki·εn dt
 *     θ̂ += ω̂·Ts
 * 再加上反电势过零法测真实电频率、以及三重锁定判据。
 *
 * 把这部分抽出来，新增观测器实现时只需要写"反电势估计"那几十行。
 */

#ifndef __FOC_OBS_ANGLE_H__
#define __FOC_OBS_ANGLE_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- 诊断：最近一次的归一化相位误差 εn 与反电势幅值 |E| ----
 * 切换瞬态分析用。定义在 foc_obs_angle.c，由 foc.c 的 TRACE 读取。 */
extern volatile float g_obs_eps_n;
extern volatile float g_obs_emf_v;

/* ---- 共享整定参数（20 kHz 下） ---- */
#define OBS_ANG_TS            25.0e-6f    /* 与 FOC_ISR_PERIOD_US 一致（40kHz）*/
#define OBS_ANG_OMEGA_MAX     5000.0f     /* ω̂ 上下限，≈800Hz 电频率 */
#define OBS_ANG_PLL_KP        80.0f       /* 归一化误差的 PLL 增益 */
#define OBS_ANG_PLL_KI        6400.0f     /* Kp/Ki 决定 ωn≈80rad/s、ζ≈0.5 */
#define OBS_ANG_INTG_MAX      600.0f      /* 积分限幅（只需覆盖前馈残差） */
#define OBS_ANG_LOCK_SIN_MAX  0.25f       /* |εn| 小于此值算相位对齐 */
#define OBS_ANG_LOCK_CYCLES   2000U       /* 连续 2000 拍(100ms)才算锁定 */
#define OBS_ANG_ZC_WIN_TICKS  5000U       /* 过零统计窗口 125ms @40kHz */
#define OBS_ANG_ZC_MIN_EMF    0.020f      /* 幅值小于 20mV 不计数（纯噪声） */

/** 角度提取器状态。每个观测器实现各自持有一个实例。 */
typedef struct
{
    float    theta;        /* 估算电角度 [rad]，[0, 2π) */
    float    omega;        /* 估算电角速度 [rad/s] */
    float    intg;         /* PLL 积分项 */
    float    omega_ff;     /* 频率前馈 [rad/s]，来自 I/f 指令 */
    float    emf;          /* 反电势幅值 [V] */
    float    emf_hz;       /* 过零法实测电频率 [Hz] */

    uint16_t ok_cnt;
    uint16_t bad_cnt;
    uint8_t  locked;

    uint32_t zc_cnt;
    uint32_t zc_ticks;
    uint8_t  zc_last;      /* 0=未建立 1=Eα>0 2=Eα<0 */
} foc_obs_angle_t;

/** 初始化/复位（theta0 用于 I/f → 闭环的平滑接管） */
void FOC_OBS_AngleInit(foc_obs_angle_t *s, float theta0);

/** 设置频率前馈 [rad/s] */
void FOC_OBS_AngleSetOmegaFF(foc_obs_angle_t *s, float w);

/**
 * @brief  用估出的 αβ 反电势更新角度、速度、锁定状态
 * @param  Ea,Eb  反电势估计（应已滤除开关噪声）
 * @note   每个 PWM 周期调用一次（20 kHz）
 */
void FOC_OBS_AngleUpdate(foc_obs_angle_t *s, float Ea, float Eb);

#ifdef __cplusplus
}
#endif

#endif /* __FOC_OBS_ANGLE_H__ */
