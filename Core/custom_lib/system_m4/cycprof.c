/**
 * @file    cycprof.c
 * @brief   FOC 中断分段耗时剖析实现。
 */

#include "cycprof.h"
#include <stdio.h>

volatile uint8_t  g_cyc_en = 0U;
volatile uint32_t g_cyc[CYC_N] = {0U};

/* 段名，与 foc.c / stm32g4xx_it.c 里的 CYC_MARK 编号一一对应 */
static const char *const s_name[CYC_N] =
{
    "0 entry            ",   /* 中断入口（stm32g4xx_it.c）   */
    "1 calib+entry      ",   /* 零漂步进 + 进控制函数        */
    "2 state+angle      ",   /* 状态机 + I/f 角度积分        */
    "3 update sin/cos   ",   /* CORDIC sin/cos               */
    "4 speed loop       ",   /* 速度环                       */
    "5 current loop     ",   /* ADC 读取 + Clarke/Park + PI   */
    "6 inv park         ",   /* 逆 Park                      */
    "7 observer         ",   /* 观测器（如 FLUX）             */
    "8 auto switch      ",   /* 自动切换判据                  */
    "9 svpwm + ccr      "    /* SVPWM + 写 TIM1              */
};

void CycProf_Print(uint32_t total_cycles)
{
    uint32_t i;
    uint32_t sum = 0U;

    printf("--- CYCPROF (cycles @170MHz) ---\r\n");

    for (i = 1U; i < CYC_N; i++)
    {
        const uint32_t d = g_cyc[i] - g_cyc[i - 1U];   /* 无符号减法自动处理回绕 */

        sum += d;
        printf("%s %6u  (%u.%02u us)\r\n",
               s_name[i], (unsigned)d,
               (unsigned)(d / 170U), (unsigned)((d % 170U) * 100U / 170U));
    }

    /* mark9 之后到中断结束：VOFA 16 通道写入 + DWT 收尾 */
    {
        const uint32_t d = total_cycles - (g_cyc[CYC_N - 1U] - g_cyc[0]);

        sum += d;
        printf("10 vofa + tail     %6u  (%u.%02u us)\r\n",
               (unsigned)d,
               (unsigned)(d / 170U), (unsigned)((d % 170U) * 100U / 170U));
    }

    printf("SUM %u  vs measured %u\r\n", (unsigned)sum, (unsigned)total_cycles);
    printf("--- end ---\r\n");
}
