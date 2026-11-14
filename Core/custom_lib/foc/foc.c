/**
 * @file    foc.c
 * @brief   FOC 核心算法 — 强拖模式（逆 Park → SVPWM 马鞍波）
 */

#include "foc.h"
#include "foc_current.h"
#include "foc_obs.h"
#include "foc_obs_angle.h"   /* 切换瞬态诊断用 g_obs_eps_n / g_obs_emf_v */
#include "foc_fastmath.h"    /* CORDIC 硬件 sin/cos/atan2 */
#include "cycprof.h"         /* 中断分段耗时剖析 */
#include <string.h>
#include <stdio.h> 
#include <math.h>
#include "tim.h" 



/* ================================================================== */
/*                    全局句柄（单例）                                  */
/* ================================================================== */
static FOC_Handle_t g_foc;          /* 全局 FOC 实例 */
static FOC_Handle_t *p_foc = NULL;  /* 快速访问指针   */
volatile uint8_t g_foc_event_flag = 0;//事件标志位，用于通知主循环处理事件


FOC_Handle_t *FOC_GetHandle(void)
{
    return &g_foc;
}

/* ================================================================== */
/*                        初始化                                      */
/* ================================================================== */
void FOC_Init(FOC_Handle_t *foc)
{
    if (foc == NULL) return;

    memset(foc, 0, sizeof(FOC_Handle_t));

    /* 硬件参数 */
    foc->pwm_period   = FOC_PWM_PERIOD;         /* 2124 -> 40kHz */
    foc->pwm_period_f = (float)FOC_PWM_PERIOD;  /* 2124.0f       */
    foc->Vbus         = FOC_VBUS_DEFAULT;// 24.0f
    foc->pole_pairs   = FOC_POLE_PAIRS;// 7

    /* SVPWM 每拍要用的两个除法结果，提前算好（Vbus / ARR 运行期不变） */
    {
        const float half_vbus = (foc->Vbus > 0.2f) ? (foc->Vbus * 0.5f) : 0.1f;

        foc->inv_half_vbus = 1.0f / half_vbus;
        foc->dtc_ratio     = (float)FOC_DEADTIME_COUNTS / (2.0f * foc->pwm_period_f);
    }

    /* 默认强拖参数 */
    foc->state            = FOC_STATE_IDLE;
    foc->target_freq      = 0.0f;       // 目标频率
    foc->current_freq     = 0.0f;       // 当前频率
    foc->ramp_rate        = 20.0f;      // 斜坡速率 Hz/s  
    foc->voltage_setting  = 2.0f;       // 电压幅值 V
    foc->voltage_min      = 0.1f;       // 电流环/预对齐时使用
    foc->voltage_max      = foc->Vbus * 0.8f;  /* 限制 80% Vbus */

    /* ---- 电流环默认参数 ---- */
    foc->Ia = foc->Ib = foc->Ic = 0.0f;
    foc->I_alpha = foc->I_beta = 0.0f;
    foc->Id = foc->Iq = 0.0f;
    foc->Id_ref = 0.0f;
    foc->Iq_ref = 0.0f;
    foc->Iq_ref_target = 0.0f;
    foc->Kp_i = FOC_CURRENT_KP;
    foc->Ki_i = FOC_CURRENT_KI;
    foc->Vd_int = 0.0f;
    foc->Vq_int = 0.0f;
    foc->current_loop_en = 0U;
    foc->dtc_en          = 1U;      /* 死区补偿默认开 */
    foc->voltage_test_en = 0U;
    foc->dc_test_en      = 0U;

    /* ---- 无感观测默认值 ---- */
    foc->theta_if        = 0.0f;
    foc->sensorless_en   = 0U;
    foc->sensorless_auto = 1U;
    foc->obs_switch_hz   = FOC_OBS_SWITCH_HZ_DEFAULT;

    /* ---- 速度环默认关闭（用 SPD 命令开启）---- */
    foc->speed_loop_en   = 0U;
    foc->speed_target_hz = 0.0f;
    foc->speed_intg      = 0.0f;
    foc->Kp_s            = FOC_SPEED_KP;
    foc->Ki_s            = FOC_SPEED_KI;

    /* ---- 切换软过渡 + I/f 参数锁存 ---- */
    foc->theta_blend     = 0.0f;
    foc->blend_cnt       = 0U;
    foc->obs_theta_off   = 0.0f;
    foc->obs_iq_sign     = 1.0f;
    foc->freq_if         = 0.0f;
    foc->iq_if           = 0.0f;
    foc->sw_cool         = 0U;
    foc->sw_ok_cnt       = 0U;
    foc->dth_f           = 0.0f;
    foc->sw_cnt          = 0U;
    foc->exit_lost       = 0U;
    foc->exit_run        = 0U;
    foc->exit_fhat       = 0.0f;
    foc->exit_dth        = 0.0f;

    /* 上电先 50%：三相平均 Vbus/2，给自举电容充电 */
    foc->Ta = foc->Tb = foc->Tc = 0.5f;
    foc->CCR1 = foc->CCR2 = foc->CCR3 = (uint16_t)(foc->pwm_period_f * 0.5f);
    FOC_UpdatePWM(foc);

    /* 保存全局指针 */
    p_foc = foc;

    /* 打开 CORDIC 协处理器时钟（sin/cos/atan2 走硬件） */
    FM_Init();

    printf("FOC_Init: OK, PWM=%uHz, PolePairs=%u\r\n",
           (unsigned)FOC_PWM_FREQ_HZ, (unsigned)foc->pole_pairs);
}

/* ================================================================== */
/*                    启动强拖                                        */
/* ================================================================== */
void FOC_StartForcedRotation(FOC_Handle_t *foc,
                             float target_freq_hz,
                             float voltage_v)   
{
    if (foc == NULL) return;        /* 空指针检查 */

    /* 参数合理性检查 */
    if (target_freq_hz < 0.5f)  target_freq_hz = 0.5f;      // 最低 0.5Hz
    if (target_freq_hz > 600.0f) target_freq_hz = 600.0f;       // 上限 600Hz（800Hz 撞 ω̂ 限幅）

    if (voltage_v < foc->voltage_min) voltage_v = foc->voltage_min;     // 最低 0.5V
    if (voltage_v > foc->voltage_max) voltage_v = foc->voltage_max;     // 最高 80% Vbus

    foc->target_freq     = target_freq_hz;      // 目标频率
    foc->voltage_setting = voltage_v;       // 电压幅值
    foc->current_freq    = 0.0f;        // 当前频率
    foc->theta_elec      = 0.0f;       // 电角度
    foc->loop_count      = 0;          // 计数器清零

    foc->state = FOC_STATE_RAMPING;     // 进入斜坡上升状态

    printf("FOC_Start: target=%dHz, voltage=%dmV\r\n",
           (int)target_freq_hz, (int)(voltage_v * 1000.0f));// 打印启动信息
}

/* ================================================================== */
/*             启动电流环模式（I/f + d/q 电流环）                      */
/* ================================================================== */
void FOC_StartCurrentMode(FOC_Handle_t *foc,
                          float target_freq_hz,
                          float iq_ref_a)
{
    if (foc == NULL) return;

    if (target_freq_hz < 0.5f)  target_freq_hz = 0.5f;
    if (target_freq_hz > 600.0f) target_freq_hz = 600.0f;

    if (iq_ref_a >  FOC_CURRENT_LIMIT_A) iq_ref_a =  FOC_CURRENT_LIMIT_A;
    if (iq_ref_a < -FOC_CURRENT_LIMIT_A) iq_ref_a = -FOC_CURRENT_LIMIT_A;

    foc->target_freq   = target_freq_hz;
    foc->Iq_ref_target = iq_ref_a;
    foc->Iq_ref        = 0.0f;
    foc->current_freq  = 0.0f;
    foc->theta_elec    = 0.0f;
    foc->theta_if      = 0.0f;
    foc->sensorless_en = 0U;
    foc->Vd_int        = 0.0f;
    foc->Vq_int        = 0.0f;
    foc->state         = FOC_STATE_RAMPING;
    foc->current_loop_en = 1U;

    /* 每次启动都关掉速度环，避免上一次的积分带进来 */
    foc->speed_loop_en   = 0U;
    foc->speed_intg      = 0.0f;
    foc->speed_target_hz = target_freq_hz;   /* 无感模式下的频率锚点 */
    foc->blend_cnt       = 0U;
    foc->theta_blend     = 0.0f;
    foc->freq_if         = 0.0f;
    foc->iq_if           = iq_ref_a;
    foc->sw_cool         = 0U;
    foc->sw_ok_cnt       = 0U;
    foc->dth_f           = 0.0f;

    printf("FOC_CurrentMode: %dHz %dmA\r\n",
           (int)target_freq_hz, (int)(iq_ref_a * 1000.0f));
}

/* ================================================================== */
/*                    停止电机                                        */
/* ================================================================== */
void FOC_Stop(FOC_Handle_t *foc)
{
    if (foc == NULL) return;

    foc->state        = FOC_STATE_IDLE;     // 停止状态
    foc->target_freq  = 0.0f;       // 目标频率
    foc->current_freq = 0.0f;
    foc->theta_elec   = 0.0f;
    foc->Vd           = 0.0f;
    foc->Vq           = 0.0f;
    foc->V_alpha      = 0.0f;
    foc->V_beta       = 0.0f;

    /* 电流环复位，避免下次启动时积分/参考残留 */
    foc->Id_ref       = 0.0f;
    foc->Iq_ref       = 0.0f;
    foc->Iq_ref_target = 0.0f;
    foc->Vd_int       = 0.0f;
    foc->Vq_int       = 0.0f;
    foc->voltage_test_en = 0U;
    foc->Vd_test      = 0.0f;
    foc->dc_test_en   = 0U;
    foc->sensorless_en = 0U;
    foc->blend_cnt    = 0U;
    foc->theta_blend  = 0.0f;
    foc->freq_if      = 0.0f;
    foc->sw_cool      = 0U;
    FOC_OBS_Init();

    /* 输出 50% 占空比（三相中点，电机不转） */
    foc->Ta = 0.5f;
    foc->Tb = 0.5f;
    foc->Tc = 0.5f;
    FOC_UpdatePWM(foc);

    printf("FOC_Stop\r\n");
}

/* ================================================================== */
/*              I/f → 无感 切换（统一入口）                           */
/* ================================================================== */

/* ---- 切换瞬态轨迹（诊断用）----
 * 切换瞬间的失步发生在几十毫秒内，STATUS 采样(~5Hz)看不到过程。
 * 这里每 10 拍(0.5ms)记一个点，共 600 点 = 300ms，
 * 播完后由主循环调用 FOC_TracePrint() 输出汇总。 */
#define FOC_TR_DECIM   5U
#define FOC_TR_N       600U

typedef struct
{
    float   w;      /* ω̂ [rad/s]        */
    float   eps;    /* εn (归一化)        */
    float   emf;    /* |E| [V]           */
    float   iqref;  /* Iq_ref_target [A] */
    float   sref;   /* speed_target_hz    */
    float   sintg;  /* speed_intg [A]    */
    float   id;     /* Id [A]            */
    uint8_t sens;   /* 当拍是否无感       */
} foc_tr_pt_t;

static foc_tr_pt_t s_tr[FOC_TR_N];
static uint16_t    s_tr_n;
static uint8_t     s_tr_on;
static uint8_t     s_tr_tick;
static uint8_t     s_tr_ready;

static void FOC_TraceStart(void)
{
    s_tr_n     = 0U;
    s_tr_tick  = 0U;
    s_tr_on    = 1U;
    s_tr_ready = 0U;
}

uint8_t FOC_TraceReady(void)
{
    return s_tr_ready;
}

void FOC_TracePrint(void)
{
    static const uint16_t idxs[8] = { 0U, 10U, 20U, 40U, 80U, 160U, 320U, 599U };
    uint16_t i;
    float    eps_sum = 0.0f;
    float    emf_min = 1.0e9f;
    float    emf_max = -1.0e9f;
    uint16_t pos_cnt = 0U;
    uint16_t sens_cnt = 0U;

    s_tr_ready = 0U;

    if (s_tr_n == 0U)
    {
        printf("TRACE: no data\r\n");
        return;
    }

    for (i = 0U; i < s_tr_n; i++)
    {
        if (i < 200U)                     /* 前 100ms */
        {
            eps_sum += s_tr[i].eps;
            if (s_tr[i].eps > 0.5f) { pos_cnt++; }
        }
        if (s_tr[i].emf < emf_min) { emf_min = s_tr[i].emf; }
        if (s_tr[i].emf > emf_max) { emf_max = s_tr[i].emf; }
        if (s_tr[i].sens != 0U)    { sens_cnt++; }
    }

    /* 前 100ms 的平均 εn 与正饱和占比：符号就能判断 PLL 是不是推反了 */
    printf("TRACE n=%u  epsAvg(first100ms)=%d  eps>0.5=%u%%  emf=%d..%dmV  sensOn=%u/%u\r\n",
           (unsigned)s_tr_n,
           (int)((eps_sum / 200.0f) * 1000.0f),
           (unsigned)((pos_cnt * 100U) / 200U),
           (int)(emf_min * 1000.0f),
           (int)(emf_max * 1000.0f),
           (unsigned)sens_cnt,
           (unsigned)s_tr_n);

    /* ---- 密集轨迹：0~200ms，每 2ms 一个点（索引步长 4），用于定位尖峰 ---- */
    {
        const uint16_t step = 4U;
        const uint16_t n    = (s_tr_n < 400U) ? s_tr_n : (uint16_t)400U;
        uint16_t k, cnt;

        printf("DENSE w(rad/s):\r\n");
        for (k = 0U, cnt = 0U; k < n; k += step, cnt++)
        {
            if ((cnt % 20U) == 0U) { printf(" %ut:", (unsigned)(k / 2U)); }
            printf(" %d", (int)s_tr[k].w);
            if ((cnt % 20U) == 19U) { printf("\r\n"); }
        }
        printf("\r\nDENSE E(mV)/IqRef(mA):\r\n");
        for (k = 0U, cnt = 0U; k < n; k += step, cnt++)
        {
            if ((cnt % 10U) == 0U) { printf(" %ut:", (unsigned)(k / 2U)); }
            printf(" %d/%d", (int)(s_tr[k].emf * 1000.0f), (int)(s_tr[k].iqref * 1000.0f));
            if ((cnt % 10U) == 9U) { printf("\r\n"); }
        }
        printf("\r\nDENSE Id(mA):\r\n");
        for (k = 0U, cnt = 0U; k < n; k += step, cnt++)
        {
            if ((cnt % 20U) == 0U) { printf(" %ut:", (unsigned)(k / 2U)); }
            printf(" %d", (int)(s_tr[k].id * 1000.0f));
            if ((cnt % 20U) == 19U) { printf("\r\n"); }
        }
        printf("\r\n");
    }

    /* ω̂ 轨迹 @ 0/5/10/20/40/80/160/300 ms */
    printf("TRACE w @0/5/10/20/40/80/160/300ms:");
    for (i = 0U; i < 8U; i++)
    {
        uint16_t k = idxs[i];
        if (k >= s_tr_n) { k = (uint16_t)(s_tr_n - 1U); }
        printf(" %d", (int)s_tr[k].w);
    }
    printf("\r\n");

    /* εn ×1000 轨迹，同一时间点 */
    printf("TRACE eps*1000 @same:");
    for (i = 0U; i < 8U; i++)
    {
        uint16_t k = idxs[i];
        if (k >= s_tr_n) { k = (uint16_t)(s_tr_n - 1U); }
        printf(" %d", (int)(s_tr[k].eps * 1000.0f));
    }
    printf("\r\n");

    /* |E| 与 IqRef/Id 轨迹，同一时间点 */
    printf("TRACE E(mV) @same:");
    for (i = 0U; i < 8U; i++)
    {
        uint16_t k = idxs[i];
        if (k >= s_tr_n) { k = (uint16_t)(s_tr_n - 1U); }
        printf(" %d", (int)(s_tr[k].emf * 1000.0f));
    }
    printf("\r\n");

    printf("TRACE IqRef(mA)/Id(mA) @same:");
    for (i = 0U; i < 8U; i++)
    {
        uint16_t k = idxs[i];
        if (k >= s_tr_n) { k = (uint16_t)(s_tr_n - 1U); }
        printf(" %d/%d", (int)(s_tr[k].iqref * 1000.0f), (int)(s_tr[k].id * 1000.0f));
    }
    printf("\r\n");

    printf("TRACE spdTgt(mHz)/intg(mA) @same:");
    for (i = 0U; i < 8U; i++)
    {
        uint16_t k = idxs[i];
        if (k >= s_tr_n) { k = (uint16_t)(s_tr_n - 1U); }
        printf(" %d/%d", (int)(s_tr[k].sref * 1000.0f), (int)(s_tr[k].sintg * 1000.0f));
    }
    printf("\r\n");
}

/* ================================================================== */
void FOC_EnterSensorless(void)
{
    FOC_Handle_t *foc = FOC_GetHandle();
    float dth;

    if (foc == NULL) return;
    if (foc->sensorless_en != 0U) return;

    /* 1. 锁存 I/f 参数（退回时恢复） */
    foc->freq_if = foc->current_freq;
    foc->iq_if   = foc->Iq_ref_target;

    /* 2. 无扰交接：**保留已经收敛的 θ̂**，用软过渡把控制角从 θ_if
     *    平滑搬到 (θ̂ + obs_theta_off)。
     *
     * 为什么不能重置观测器：实测 dth 约 1.3rad（≈72°），把 θ̂ 强行拉回 θ_if
     * 等于给观测器一个接近奇点的起点，会直接发散。
     *
     * 注意：theta_blend 必须把 obs_theta_off 一起算进去！
     * 控制角用的是 (θ̂ + off)，如果这里只减 (θ̂ - θ_if)，
     * 切换那一拍控制角就会凭空跳 off（实测 off=1571 时 Id 瞬间 -4224mA）。
     */
    dth = (FOC_OBS_GetTheta() + foc->obs_theta_off) - foc->theta_if;
    while (dth >  FOC_PI) { dth -= FOC_TWO_PI; }
    while (dth < -FOC_PI) { dth += FOC_TWO_PI; }

    foc->theta_blend = -dth;                  /* k=1 时恰好等于 θ_if，连续 */
    foc->blend_cnt   = FOC_OBS_BLEND_TICKS;

    /* 3. 频率锚定 + 速度环。
     *    前馈 = 2π*speed_target_hz（指令值，不是 ω̂，所以没有正反馈）。
     *    必须同时开速度环：无感闭环下恒定 Iq 会让空载电机持续加速，
     *    实测每次都加速到撞跑飞门限（140Hz）才被打回。 */
    foc->speed_intg      = foc->Iq_ref_target;
    foc->speed_target_hz = foc->freq_if;
    foc->speed_loop_en   = 1U;

    /* 交接时 Iq 也要跟着符号走，否则一过切换点转矩就反了 */
    foc->Iq_ref_target = foc->obs_iq_sign * foc->iq_if;
    foc->speed_intg    = foc->Iq_ref_target;

    foc->sensorless_en = 1U;
    foc->sw_cool       = 0U;
    foc->sw_ok_cnt     = 0U;
    foc->dth_f         = 0.0f;

    FOC_TraceStart();      /* 布防瞬态轨迹：300ms ω̂/εn/|E|/Id */
}

void FOC_ExitSensorless(void)
{
    FOC_Handle_t *foc = FOC_GetHandle();

    if (foc == NULL) return;
    if (foc->sensorless_en == 0U) return;

    foc->sensorless_en = 0U;
    foc->blend_cnt     = 0U;

    /* 关键：频率必须恢复成 I/f 的指令值，不能用 ω̂/2π！
     * 否则 ω̂ 的偏差会被当成指令频率 → 当前馈喂回 PLL → 正反馈棘轮。 */
    if (foc->freq_if > 0.0f)
    {
        foc->current_freq = foc->freq_if;
    }

    /* 无感期间 current_freq 被写成 ω̂/2π，可能已经把状态机推到 RUNNING。
     * 状态一旦是 RUNNING 斜坡就不再生效，频率会永远卡在 freq_if。 */
    if (foc->current_freq < foc->target_freq)
    {
        foc->state = FOC_STATE_RAMPING;
    }

    /* 速度环退出，Iq 指令回到 I/f 的值 */
    foc->speed_loop_en = 0U;
    foc->Iq_ref_target = foc->iq_if;

    /* 退回 I/f：theta_if 在无感期间每拍都同步成 theta_elec，已经是连续的，
     * 千万不要再写成 FOC_OBS_GetTheta()——那会把一个失配的观测角硬塞给 I/f。 */
    foc->sw_cool  = FOC_OBS_COOLDOWN_TICKS;   /* 500ms 内不再重切 */
    foc->sw_ok_cnt = 0U;
    foc->dth_f     = 0.0f;
}

/* ================================================================== */
/*              逆 Park 变换: dq → αβ                                 */
/*              V_alpha = Vd*cos(θ) - Vq*sin(θ)                       */
/*              V_beta  = Vd*sin(θ) + Vq*cos(θ)                       */
/* ================================================================== */
static void FOC_InvPark(FOC_Handle_t *foc)
{
    /* sin/cos 已在角度更新后用 CORDIC 算好（foc->sin_th / foc->cos_th），
       这里直接复用，不再重复调用 arm_sin_f32/arm_cos_f32。 */
    const float cos_theta = foc->cos_th;
    const float sin_theta = foc->sin_th;

    foc->V_alpha = foc->Vd * cos_theta - foc->Vq * sin_theta;       // 计算 α 轴电压
    foc->V_beta  = foc->Vd * sin_theta + foc->Vq * cos_theta;       // 计算 β 轴电压
}

/* ================================================================== */
/*              逆 Clarke: αβ → 三相电压（SVPWM 内部）                */
/* ================================================================== */
static void FOC_InvClarke(float V_alpha, float V_beta,
                          float *Va, float *Vb, float *Vc)
{
    *Va =  V_alpha;
    *Vb = -0.5f * V_alpha + FOC_SQRT3_OVER_2 * V_beta;
    *Vc = -0.5f * V_alpha - FOC_SQRT3_OVER_2 * V_beta;
}

/* ================================================================== */
/*          死区补偿系数：电流方向，过零点线性过渡                     */
/*          返回 -1..+1；|i| >= th 时饱和到 ±1                        */
/* ================================================================== */
static float FOC_CompFactor(float i, float th)
{
    if (th <= 0.0f) return 0.0f;
    if (i >  th) return  1.0f;
    if (i < -th) return -1.0f;
    return i / th;
}

/* ================================================================== */
/*          SVPWM（最小值-最大值注入法 = 等效七段式 SVPWM）            */
/*          输入: V_alpha, V_beta, Vbus                                */
/*          输出: Ta, Tb, Tc ∈ [0, 1]  →  CCR1/2/3                    */
/* ================================================================== */
static void FOC_SVPWM(FOC_Handle_t *foc)
{
    float Va, Vb, Vc;
    float Vmin, Vmax, Voffset;
    float duty;

    /* 1. αβ → 三相正弦电压 */
    FOC_InvClarke(foc->V_alpha, foc->V_beta, &Va, &Vb, &Vc);

    /* 1.5 保存零序注入前的三相正弦电压（供 VOFA 调试对比） */
    foc->Va_sin = Va;            /* 在注入零序之前保存 */
    foc->Vb_sin = Vb;
    foc->Vc_sin = Vc;

    /* 2. 计算零序注入分量 = (Vmax + Vmin) / 2
     *    这是 SVPWM 与 SPWM 的唯一区别 —— 一行代码带来 15% 电压裕量 */
    Vmin = Va;
    if (Vb < Vmin) Vmin = Vb;
    if (Vc < Vmin) Vmin = Vc;

    Vmax = Va;
    if (Vb > Vmax) Vmax = Vb;
    if (Vc > Vmax) Vmax = Vc;

    Voffset = (Vmin + Vmax) * 0.5f;

    /* 3. 注入零序 → 马鞍波形 */
    Va -= Voffset;
    Vb -= Voffset;
    Vc -= Voffset;

    /* 4. 电压 → 占空比 [0, 1]
     *    占空比 = (Vx / (Vbus/2) + 1) / 2
     *    中点电压 Vbus/2 对应 50% 占空比 */
    /* 倒数已在 FOC_Init 预计算（1/(Vbus/2)），三相共用，每拍只做乘法。
       原来这里是三次 VDIV，每次约 14 周期且阻塞流水。 */
    {
        const float inv_half_vbus = foc->inv_half_vbus;

        /* A 相 */
        duty = (Va * inv_half_vbus + 1.0f) * 0.5f;
        if      (duty > 1.0f) duty = 1.0f;
        else if (duty < 0.0f) duty = 0.0f;
        foc->Ta = duty;

        /* B 相 */
        duty = (Vb * inv_half_vbus + 1.0f) * 0.5f;
        if      (duty > 1.0f) duty = 1.0f;
        else if (duty < 0.0f) duty = 0.0f;
        foc->Tb = duty;

        /* C 相 */
        duty = (Vc * inv_half_vbus + 1.0f) * 0.5f;
        if      (duty > 1.0f) duty = 1.0f;
        else if (duty < 0.0f) duty = 0.0f;
        foc->Tc = duty;
    }

    /* 5. 死区补偿 -------------------------------------------------------
     * 电流为正（逆器→电机）时，死区期间由下管二极管续流，输出电压偏低，
     * 需要把占空比补回来；电流为负时相反。量级 = t_dead / T。
     * 过零点用线性过渡（而不是硬切符号），否则小电流时补偿会自己抖起来。 */
    if (foc->dtc_en)
    {
        const float dtc = foc->dtc_ratio;   /* 预计算，不再每拍除 */
        const float th  = FOC_DEADTIME_COMP_DB;

        foc->Ta += dtc * FOC_CompFactor(foc->Ia, th);
        foc->Tb += dtc * FOC_CompFactor(foc->Ib, th);
        foc->Tc += dtc * FOC_CompFactor(foc->Ic, th);
    }

    /* 补偿后重新限幅，保证 duty ∈ [0,1] */
    if (foc->Ta > 1.0f) foc->Ta = 1.0f;
    if (foc->Ta < 0.0f) foc->Ta = 0.0f;
    if (foc->Tb > 1.0f) foc->Tb = 1.0f;
    if (foc->Tb < 0.0f) foc->Tb = 0.0f;
    if (foc->Tc > 1.0f) foc->Tc = 1.0f;
    if (foc->Tc < 0.0f) foc->Tc = 0.0f;

    /* 6. 占空比 → TIM1 CCR 寄存器值
     *    PWM 模式 2, 中心对齐:
     *    CCR = ARR * (1 - duty)  →  duty=0.5 时 CCR=ARR/2=2125 ✓ */
    foc->CCR1 = (uint16_t)((1.0f - foc->Ta) * foc->pwm_period_f);
    foc->CCR2 = (uint16_t)((1.0f - foc->Tb) * foc->pwm_period_f);
    foc->CCR3 = (uint16_t)((1.0f - foc->Tc) * foc->pwm_period_f);

    /* 安全钳位 */
    if (foc->CCR1 > foc->pwm_period) foc->CCR1 = foc->pwm_period;
    if (foc->CCR2 > foc->pwm_period) foc->CCR2 = foc->pwm_period;
    if (foc->CCR3 > foc->pwm_period) foc->CCR3 = foc->pwm_period;
}

/* ================================================================== */
/*              更新 TIM1 比较寄存器                                   */
/*              在更新中断中调用，靠预装载自动同步到下一周期           */
/* ================================================================== */
void FOC_UpdatePWM(FOC_Handle_t *foc)
{
    if (foc == NULL) return;

    /* ---- 硬件通道映射（实测结果，万用表线电压验证） --------------------
     *   TIM1_CH1 -> 输出 W 相
     *   TIM1_CH2 -> 输出 V 相
     *   TIM1_CH3 -> 输出 U 相
     *
     * 而电流传感器是 IU->U、IV->V，所以驱动的 A/B/C 和采样的 U/V/W
     * 必须对齐，否则 Id/Iq 是假的 → PI 拿假反馈必然失控。
     * 做法：A 相（Ta）写到 CH3，C 相（Tc）写到 CH1，B 相（Tb）保持 CH2。
     * 验证方法：VD 0.5 时 U 相应为最高电压，此时 Ia 应为正、Ib/Ic 为负。
     * ------------------------------------------------------------------ */
    TIM1->CCR1 = foc->CCR3;     /* CH1 -> W 相，装 C 相占空比 */
    TIM1->CCR2 = foc->CCR2;     /* CH2 -> V 相，装 B 相占空比 */
    TIM1->CCR3 = foc->CCR1;     /* CH3 -> U 相，装 A 相占空比 */
}

/* ================================================================== */
/*      强拖迭代（在 TIM1 更新中断 HAL 回调中调用，20kHz）             */
/*      数据流: 角度推进 → 逆Park → SVPWM → CCR 写入                  */
/* ================================================================== */

/* sin/cos 缓存更新：走 CORDIC 硬件，一次运算同时出 sin 与 cos。 */
static inline void FOC_UpdateSinCos(FOC_Handle_t *foc)
{
    FM_SinCos(foc->theta_elec, &foc->sin_th, &foc->cos_th);
}

void FOC_ForcedRotation_ISR(FOC_Handle_t *foc)
{
    if (foc == NULL) return;

    CYC_MARK(1);

    /* ---- 静态直流矢量测试：三相占空比固定，不经过 SVPWM、不开关 ----
     * 没有死区、没有纹波、没有采样时序问题，是判断相序/极性的唯一无歧义手段。
     * 3 秒自动退出，避免长时间通直流发热。 */
    if (foc->dc_test_en)
    {
        FOC_UpdateSinCos(foc);        /* 直流测试不推角度，但 Park 仍需 sin/cos */
        FOC_CurrentSample_ISR(foc);   /* 只测量不控制 */

        /* 硬件级保护：DC 测试把直流直接加到绕组（相电阻只有 ~0.1Ω），
           电源限流不可靠，必须靠这里兑底。超过 1.5A 立即停机。 */
        if ((foc->Ia > FOC_DC_ABORT_A) || (foc->Ia < -FOC_DC_ABORT_A) ||
            (foc->Ib > FOC_DC_ABORT_A) || (foc->Ib < -FOC_DC_ABORT_A) ||
            (foc->Ic > FOC_DC_ABORT_A) || (foc->Ic < -FOC_DC_ABORT_A))
        {
            foc->dc_test_en = 0U;
            FOC_Stop(foc);
            return;
        }

        foc->Ta = foc->Ta_dc;
        foc->Tb = foc->Tb_dc;
        foc->Tc = foc->Tc_dc;

        foc->CCR1 = (uint16_t)((1.0f - foc->Ta) * foc->pwm_period_f);
        foc->CCR2 = (uint16_t)((1.0f - foc->Tb) * foc->pwm_period_f);
        foc->CCR3 = (uint16_t)((1.0f - foc->Tc) * foc->pwm_period_f);
        FOC_UpdatePWM(foc);

        foc->dc_ticks++;
        if (foc->dc_ticks > (3U * FOC_PWM_FREQ_HZ))
        {
            /* 超时必须把占空比恢复成 50%，否则 CCR 停在直流矢量上会持续通电 */
            foc->dc_test_en = 0U;
            FOC_Stop(foc);
        }
        return;
    }

    /* ---- 状态机 ---- */
    switch (foc->state)
    {
    case FOC_STATE_IDLE:
        /* 不输出，保持当前 CCR 不变 */
        return;

    case FOC_STATE_RAMPING:
    {
        /* 频率斜坡上升 */
        float dt     = (float)FOC_ISR_PERIOD_US * 1e-6f;   /* 50us = 0.00005s */
        float step   = foc->ramp_rate * dt;                 /* 每步增加的频率 */
        foc->current_freq += step;

        if (foc->current_freq >= foc->target_freq)
        {
            foc->current_freq = foc->target_freq;
            foc->state = FOC_STATE_RUNNING;
            g_foc_event_flag |= FOC_EVENT_RAMP_DONE;  // ← 仅设标志，不 printf
        }

        /* RAMPING 继续往下执行 */
        break;
    }

    case FOC_STATE_RUNNING:
        /* 稳定运行，继续往下执行 */
        break;

    case FOC_STATE_FAULT:
    default:
        return;
    }

    /* ---- 角度推进 ---- */
    if (foc->sensorless_en == 0U)
    {
        /* I/f 开环：频率指令积分成角度 */
        foc->omega_elec = FOC_TWO_PI * foc->current_freq;
        {
            float dt = (float)FOC_ISR_PERIOD_US * 1e-6f;
            foc->theta_if += foc->omega_elec * dt;
        }

        while (foc->theta_if >= FOC_TWO_PI) { foc->theta_if -= FOC_TWO_PI; }
        while (foc->theta_if <  0.0f)       { foc->theta_if += FOC_TWO_PI; }

        foc->theta_elec = foc->theta_if;

        /* 锁存 I/f 指令频率：退回时用它恢复 current_freq */
        foc->freq_if = foc->current_freq;
    }
    else
    {
        /* 无感闭环：角度来自观测器。
         * 切换后的前 50ms 做角度软过渡：把切换瞬间的角度差线性衰减到 0，
         * 避免电流矢量一次性跳变（实测 I/f 负载角可达 68°）造成力矩冲击。 */
        const float w_hat  = FOC_OBS_GetOmega();
        const float f_hat  = w_hat / FOC_TWO_PI;
        const float f_lim  = (FOC_OBS_RUNAWAY_RATIO * foc->freq_if) + FOC_OBS_RUNAWAY_HZ;

        if ((foc->blend_cnt == 0U) && (foc->freq_if > 0.0f) && (f_hat > f_lim))
        {
            /* ---- 跑飞保护：观测角失配导致自加速，立即退回 I/f ----
             * 恒定 Iq 驱动空载电机本来就会一直加速，必须靠速度环定住；
             * 速度环没开（或跟不上）时这里兜底，防止撞 ω̂ 上限。
             * 注意：必须走统一的 FOC_ExitSensorless()，否则 speed_loop_en /
             * Iq_ref_target 会残留，电机变成“只有 200mA”的羸弱状态。
             *
             * blend_cnt != 0 时**不武装**：软过渡期间控制角还在从 θ_if
             * 滑向 θ̂，观测器看到的电压矢量本身在转，ω̂ 会有一次几十毫秒的
             * 冲高（实测 927→1972rad/s 再回到 940）。那是过渡伪迹不是真跑飞，
             * 此时允许出口会把本来能稳下来的交接误杀掉。 */
            const float keep_theta = foc->theta_if;
            foc->exit_run++;
            foc->exit_fhat = f_hat;
            {
                float d = FOC_OBS_GetTheta() - keep_theta;
                while (d >  FOC_PI) { d -= FOC_TWO_PI; }
                while (d < -FOC_PI) { d += FOC_TWO_PI; }
                foc->exit_dth = d;
            }
            FOC_ExitSensorless();
            foc->theta_if   = keep_theta;   /* 不用失配的观测角去跩 I/f 角 */
            foc->theta_elec = keep_theta;
            foc->omega_elec = FOC_TWO_PI * foc->current_freq;
        }
        else
        {
            float th = FOC_OBS_GetTheta() + foc->obs_theta_off;

            if (foc->blend_cnt > 0U)
            {
                const float k = (float)foc->blend_cnt / (float)FOC_OBS_BLEND_TICKS;
                th += foc->theta_blend * k;
                while (th >= FOC_TWO_PI) { th -= FOC_TWO_PI; }
                while (th <  0.0f)       { th += FOC_TWO_PI; }
                foc->blend_cnt--;
            }

            foc->theta_elec   = th;
            foc->theta_if     = foc->theta_elec;
            foc->current_freq = f_hat;
            foc->omega_elec   = FOC_TWO_PI * foc->current_freq;
        }
    }

    /* ---- sin/cos 每拍只算一次（CORDIC），下边 Park 与 InvPark 共用 ---- */
    CYC_MARK(2);
    FOC_UpdateSinCos(foc);
    CYC_MARK(3);

    /* ---- 速度环（仅无感模式）----
     * 反馈用 ω̂/2π（无感下 current_freq 就是它，已与过零法核对一致）。
     * I/f 模式下不能用：那边转速由频率指令直接决定，闭环没意义。
     *
     * 反电势太小时（低速）ω̂ 不可信，此时退回开环电流并冻结积分器，
     * 避免拿假反馈去积分。 */
    if ((foc->speed_loop_en != 0U) && (foc->sensorless_en != 0U))
    {
        if (FOC_OBS_GetEmf() < FOC_OBS_SWITCH_EMF_MIN)
        {
            /* 无信任反馈：保持交接时的开环电流，积分器回到该值 */
            foc->speed_intg    = foc->iq_if;
            foc->Iq_ref_target = foc->iq_if;
        }
        else
        {
            const float dt_s = (float)FOC_ISR_PERIOD_US * 1e-6f;
            const float err  = foc->speed_target_hz - foc->current_freq;
            float       iq;

            foc->speed_intg += foc->Ki_s * err * dt_s;
            if (foc->speed_intg >  FOC_CURRENT_LIMIT_A) { foc->speed_intg =  FOC_CURRENT_LIMIT_A; }
            if (foc->speed_intg < -FOC_CURRENT_LIMIT_A) { foc->speed_intg = -FOC_CURRENT_LIMIT_A; }

            iq = foc->Kp_s * err + foc->speed_intg;
            if (iq >  FOC_CURRENT_LIMIT_A) { iq =  FOC_CURRENT_LIMIT_A; }
            if (iq < -FOC_CURRENT_LIMIT_A) { iq = -FOC_CURRENT_LIMIT_A; }

            foc->Iq_ref_target = foc->obs_iq_sign * iq;
        }
    }

    /* ---- 电流环或开环电压指令 ---- */
    CYC_MARK(4);
    if (foc->current_loop_en)
    {
        FOC_CurrentLoop_ISR(foc);   /* 读 ADC → Clarke/Park → PI → Vd/Vq */
    }
    else if (foc->voltage_test_en)
    {
        /* 开环纯 d 轴电压：theta 固定为 0，Va=Vd、Vb=Vc=-Vd/2。
           用来直接观察三相电流关系，绕开 PI 验证传感器相序。 */
        FOC_CurrentSample_ISR(foc);   /* 只测量不控制，保证 Ia/Ib/Ic 可见 */
        foc->Vd = foc->Vd_test;
        foc->Vq = foc->Vq_test;
    }
    else
    {
        foc->Vd = 0.0f;
        foc->Vq = foc->voltage_setting;
    }

    /* ---- 逆 Park 变换: dq → αβ ---- */
    CYC_MARK(5);
    FOC_InvPark(foc);
    CYC_MARK(6);

    /* ---- 无感观测器：用本拍施加的电压和实测电流更新角度估计 ----
     * 频率前馈的取值是本结构的关键：
     *   I/f 模式   → 用本拍的 omega_elec（就是斜坡指令）
     *   无感模式  → 用**目标频率** speed_target_hz，**不能用 ω̂**
     *
     * 为什么不能用 ω̂：ω̂ 会变成 current_freq → 又当前馈喂回 PLL，
     * 形成 ω̂→ff→ω̂ 的正反馈。实测 30 秒把 50Hz 推到 782Hz，
     * ω̂ 一直撞 5000rad/s 上限。
     *
     * 为什么不能“冻结”：没有锚点的 PLL 完全靠自己的积分器跑，
     * 恒定 Iq 下电机会持续加速，PLL 追不上→失锁→被打回 I/f（实测每次都这样）。
     *
     * 用目标频率做前馈 = 频率开环、相位闭环：
     *   - 转速被指令钉死，不会跑飞
     *   - 角度由 PLL 修正负载角，比纯 I/f 准
     * 这是这类应用（无位置传感器、频率已知）最稳的结构。 */
    if (foc->sensorless_en == 0U)
    {
        FOC_OBS_SetOmegaFF(foc->omega_elec);
    }
    else
    {
        FOC_OBS_SetOmegaFF(FOC_TWO_PI * foc->speed_target_hz);
    }
    FOC_OBS_Update(foc->V_alpha, foc->V_beta, foc->I_alpha, foc->I_beta);
    CYC_MARK(7);

    /* ---- I/f → 闭环的自动切换 -------------------------------------
     * 切换条件（三个都满足）：
     *   1. 指令电频率 > obs_switch_hz（反电势够大，观测器才可信）
     *   2. 观测器已锁定（反电势幅值够 + PLL 相位收敛）
     *   3. 观测角与 I/f 角相差 < 35°（防止锁定到 180° 反相点）
     * 切换后如果连续 100ms 失锁，自动退回 I/f。
     * -------------------------------------------------------------- */
    if ((foc->sensorless_auto != 0U) && (foc->obs_switch_hz > 0.0f))
    {
        static uint16_t lost_cnt = 0U;

        if (foc->sensorless_en == 0U)
        {
            float dth = FOC_OBS_GetTheta() - foc->theta_if;
            while (dth >  FOC_PI) { dth -= FOC_TWO_PI; }
            while (dth < -FOC_PI) { dth += FOC_TWO_PI; }

            /* ---- 交接准备条件 ----
             * 不直接信任观测器自称的 locked（噪声下会振摄），
             * 改用“三个可观测事实同时成立并持续 1 秒”：
             *   1. 指令频率已超过阀值
             *   2. 过零法实测频率与指令频率相近（不依赖模型，最诚实）
             *   3. |dth| < 1.5rad（排除锁到 180° 反相点）
             * ---------------------------------------------------- */
            /* dth 单拍抖动很大（观测器 ω̂ 抖动积分到角上），必须先平滑再判据 */
            foc->dth_f += 0.002f * (dth - foc->dth_f);   /* tau ≈ 12.5ms @40kHz */

            const float fz    = FOC_OBS_GetEmfHz();
            const float fband = FOC_OBS_SWITCH_BAND * foc->current_freq;
            const uint8_t dth_ok = ((foc->dth_f < FOC_OBS_SWITCH_DTH) &&
                                    (foc->dth_f > -FOC_OBS_SWITCH_DTH)) ? 1U : 0U;
            const uint8_t cond =
                (foc->sw_cool == 0U) &&
                (foc->current_freq >= foc->obs_switch_hz) &&
                (FOC_OBS_GetEmf() > FOC_OBS_SWITCH_EMF_MIN) &&
                (fz > (foc->current_freq - fband)) &&
                (fz < (foc->current_freq + fband)) &&
                dth_ok;

            if (cond != 0U)
            {
                if (foc->sw_ok_cnt < 60000U) { foc->sw_ok_cnt++; }
            }
            else
            {
                /* 泄漏而不是清零：单拍抖动不应该把已累积的全部作废 */
                if (foc->sw_ok_cnt > 200U) { foc->sw_ok_cnt -= 200U; }
                else                       { foc->sw_ok_cnt  = 0U;   }
            }

            if (foc->sw_ok_cnt >= FOC_OBS_SWITCH_DWELL)
            {
                FOC_EnterSensorless();
                foc->sw_cnt++;
                foc->sw_ok_cnt = 0U;
                lost_cnt = 0U;
            }
        }
        else
        {
            if (FOC_OBS_IsLocked() == 0U)
            {
                if (lost_cnt < 0xFFFFU) { lost_cnt++; }
                if (lost_cnt > FOC_OBS_LOST_TICKS)   /* 1s 失锁 -> 退回 I/f */
                {
                    foc->exit_lost++;
                    foc->exit_fhat = FOC_OBS_GetOmega() / FOC_TWO_PI;
                    foc->exit_dth  = foc->dth_f;
                    FOC_ExitSensorless();
                    lost_cnt = 0U;
                }
            }
            else
            {
                lost_cnt = 0U;
            }
        }
    }

    /* ---- SVPWM 调制: αβ → 马鞍波占空比 → CCR ---- */
    CYC_MARK(8);
    FOC_SVPWM(foc);

    /* ---- 写入 TIM1 硬件 ---- */
    FOC_UpdatePWM(foc);
    CYC_MARK(9);

    /* ---- 计数器 ---- */
    if (foc->sw_cool > 0U) { foc->sw_cool--; }

    /* ---- 切换瞬态采样（每 10 拍 = 0.5ms 一个点）---- */
    if (s_tr_on != 0U)
    {
        if (++s_tr_tick >= FOC_TR_DECIM)
        {
            s_tr_tick = 0U;
            s_tr[s_tr_n].w     = FOC_OBS_GetOmega();
            s_tr[s_tr_n].eps   = g_obs_eps_n;
            s_tr[s_tr_n].emf   = g_obs_emf_v;
            s_tr[s_tr_n].iqref = foc->Iq_ref_target;
            s_tr[s_tr_n].sref  = foc->speed_target_hz;
            s_tr[s_tr_n].sintg = foc->speed_intg;
            s_tr[s_tr_n].id    = foc->Id;
            s_tr[s_tr_n].sens  = foc->sensorless_en;
            s_tr_n++;

            if (s_tr_n >= FOC_TR_N)
            {
                s_tr_on    = 0U;
                s_tr_ready = 1U;
            }
        }
    }

    foc->loop_count++;
}