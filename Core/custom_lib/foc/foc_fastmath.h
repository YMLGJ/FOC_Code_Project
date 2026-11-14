/**
 * @file    foc_fastmath.h
 * @brief   用 STM32G4 的 CORDIC 协处理器替代软件三角函数 / atan2。
 *
 * 背景（实测数据）：
 *   - Debug 编译原来是 -O0，整条 FOC 中断 6689 周期 = 39.3us（20kHz 预算 8500）
 *   - 开 -O2 后降到 3717 周期 = 21.9us，仍占 43.7%
 *   - 其中 newlib 的 atan2f 走的是**软双精度**：
 *     `__aeabi_dadd/dmul/ddiv` 全在固件里，M4F 没有双精度硬件，
 *     单次 atan2f 约 450 周期
 *
 * CORDIC 是 G4 专门为电机控制加的硬件，q1.31、24 次迭代（6 cycle 字段），
 * 一次 sin+cos 或一次 atan2 约 30 个 CPU 周期。
 *
 * 数据格式（RM0440）：
 *   - 输入角 / 输出 sin,cos ： q1.31，其中 1.0 代表 π（正弦）、1.0 代表 1（幅值）
 *   - atan2 输出            ： q1.31，其中 1.0 代表 π
 *   - atan2 输入 x,y        ： q1.31，二者必须 |v| <= 1，且要**等比**缩放
 */

#ifndef FOC_FASTMATH_H
#define FOC_FASTMATH_H

#include <stdint.h>

/** 上电初始化：开 CORDIC 时钟。可在 FOC_Init() 里调用。 */
void FM_Init(void);

/**
 * @brief 一次 CORDIC 运算同时得到 sin 与 cos（q1.31，24 迭代）。
 * @param theta  电角度 [rad]，内部自动折到 [-π, π)
 * @param s      输出 sin
 * @param c      输出 cos
 */
void FM_SinCos(float theta, float *s, float *c);

/**
 * @brief 硬件 atan2(y, x)，返回值域 (-π, π]。
 * @note  内部按需等比缩放，规避 CORDIC 的 |arg| <= 1 约束。
 */
float FM_Atan2(float y, float x);

/**
 * @brief sqrt(x² + y²)。M4F 的 VSQRT 是硬件指令，这里直接用它，
 *        比走 CORDIC modulus 少一次量程缩放。
 */
float FM_Mag2(float x, float y);

/** 自检：把 CORDIC 结果和参考值对比打印出来（供 CORDIC 命令调用）。 */
void FM_SelfTest(void);

#endif /* FOC_FASTMATH_H */
