/**
 * @file    foc_obs.c
 * @brief   观测器分发层（多态）
 *
 * 对外仍然是原来那组 FOC_OBS_xxx() 接口，内部转发给当前选中的实现。
 * 因此上层代码（foc.c / stm32g4xx_it.c / debug.c）一行都不用改。
 *
 * 已注册的实现：
 *   FOC_OBS_OPS_VPLL  —— 电压模型反电势 + 归一化 PLL（foc_obs_vpll.c，默认）
 *
 * 计划中：
 *   FOC_OBS_OPS_SMO   —— 滑模观测器        （foc_obs_smo.c）
 *   FOC_OBS_OPS_LUEN  —— 龙伯格观测器      （foc_obs_luen.c）
 *
 * 新增实现只需：
 *   1. 写一个 foc_obs_ops_t 表（内部函数用 static）
 *   2. 在 CMakeLists.txt 里加上源文件
 *   3. 想让它可在线切换，就在 debug.c 的 OBS 命令里加一个分支
 */

#include "foc_obs.h"
#include <stddef.h>       /* NULL */

/* 当前实现：默认电压模型 + PLL（已验证可用） */
static const foc_obs_ops_t *s_ops = &FOC_OBS_OPS_VPLL;

const foc_obs_ops_t *FOC_OBS_GetOps(void)
{
    return s_ops;
}

void FOC_OBS_Select(const foc_obs_ops_t *ops)
{
    if (ops == NULL)
    {
        return;
    }

    s_ops = ops;
    s_ops->init();      /* 重置新实现的内部状态，避免旧积分/角度残留 */
}

/* ------------------------------------------------------------------ */
/* 以下为原有公共接口，全部转发到当前实现                              */
/* ------------------------------------------------------------------ */

void FOC_OBS_Init(void)
{
    s_ops->init();
}

void FOC_OBS_Reset(float theta0)
{
    s_ops->reset(theta0);
}

void FOC_OBS_SetRL(float R, float L)
{
    s_ops->set_rl(R, L);
}

void FOC_OBS_SetOmegaFF(float w)
{
    s_ops->set_omega_ff(w);
}

void FOC_OBS_Update(float V_a, float V_b, float I_a, float I_b)
{
    s_ops->update(V_a, V_b, I_a, I_b);
}

float FOC_OBS_GetTheta(void)
{
    return s_ops->get_theta();
}

float FOC_OBS_GetOmega(void)
{
    return s_ops->get_omega();
}

float FOC_OBS_GetEmf(void)
{
    return s_ops->get_emf();
}

float FOC_OBS_GetEmfHz(void)
{
    return s_ops->get_emf_hz();
}

uint8_t FOC_OBS_IsLocked(void)
{
    return s_ops->is_locked();
}
