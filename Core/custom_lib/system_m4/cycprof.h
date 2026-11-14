/**
 * @file    cycprof.h
 * @brief   FOC 中断分段耗时剖析（DWT 周期计数器）。
 *
 * 用法：
 *   CYCPROF 1    打开采样
 *   CYCPROF      打印各段周期数
 *   CYCPROF 0    关闭（关闭后每个打点只剩一次 volatile 判空，约 2 周期）
 *
 * 为什么要这个：光看"中断总耗时 2983 周期"没法定位该优化哪一段，
 * 靠猜浪费过时间（曾估 1000、实测 2983）。
 */

#ifndef CYCPROF_H
#define CYCPROF_H

#include <stdint.h>
#include "stm32g4xx_hal.h"

#define CYC_N   10U

extern volatile uint8_t  g_cyc_en;
extern volatile uint32_t g_cyc[CYC_N];

#define CYC_MARK(i)  do { if (g_cyc_en != 0U) { g_cyc[(i)] = DWT->CYCCNT; } } while (0)

void CycProf_Print(uint32_t total_cycles);

#endif /* CYCPROF_H */
