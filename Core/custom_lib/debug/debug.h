#ifndef _DEBUG_TASK_H
#define _DEBUG_TASK_H


/*vofa的通道数量
 * 原来 16 通道 = 68 字节/帧，500Hz 下就是 34KB/s，
 * 而且中断里要写 16 个 float。实际只需要看四个量 + 一个可切换诊断量，
 * 改成 5 通道（24 字节/帧），中断里的写入也从 16 降到 5。
 *
 * 通道定义：
 *   0 = 电角度 θ [rad]
 *   1 = 当前电频率 [Hz]
 *   2 = Id [A]
 *   3 = Iq [A]
 *   4 = DIAG 选中的诊断量（见 g_vofa_diag 注释）
 */
#define VOFA_CH_COUNT               5

#define VOFA_RECV_CH_COUNT               4

/*发送结构体*/
typedef struct{
    float fdata[VOFA_CH_COUNT];
    const unsigned char tail[4];          /*尾帧 0x00, 0x00, 0x80, 0x7f*/ 
}VOFA_Send_Handle_t;

/*接收结构体*/
typedef struct{
    float fdata[VOFA_RECV_CH_COUNT];
}VOFA_Recv_Handle_t;



void Debug_Task(void);

/* VOFA 第 5 个通道（index 4）的诊断量选择，可用 DIAG <n> 在线切换：
 *   0 = Ia [A]
 *   1 = ADC 原始值 IU
 *   2 = 中断耗时（CPU 周期，8500 = 20kHz 满载 / 4250 = 40kHz 满载）
 *   3 = IU 零漂计数
 *   4 = 观测角 θ̂ [rad]
 *   5 = 观测 ω̂ [rad/s]
 *   6 = 反电势幅值 |E| [V]
 *   7 = 目标频率 [Hz]
 *   8 = 故障次数
 *   9 = CFSR
 *  10 = 最近命令 ID
 *  11 = 栈已用量 [B]
 *  12 = 中断超时计数
 * 需要更多细节时用 STATUS 文本命令。 */
extern volatile uint8_t g_vofa_diag;

/* 诊断计数器：判断“命令有没有收到”、“板子有没有在复位” */
extern volatile uint16_t g_cmd_count;
/* 1=DIAG 9=START成功 10=STOP 11=START被拒 12=CAL成功 13=CAL失败 0=其他 */
extern volatile uint8_t  g_last_cmd;
extern volatile uint32_t g_boot_count;
extern volatile uint32_t g_main_loop_count;

/* ===== 文本调试通道 =====
 * 默认 printf 走 USART1(PB6)，USB 上看不到 —— 这就是排查一首盲的原因。
 * 发 “TXT 1” 后：停掉 VOFA 二进制流，printf 改为直接发到 USB CDC，
 * 用任意串口助手（或者 VOFA 接收区）就能看到可读文本。
 * 发 “TXT 0” 回到二进制 VOFA 模式。 */
extern volatile uint8_t g_txt_mode;
void dbg_putchar(int ch);        /* printf 重定向目标，由 sys_m4.c 调用 */

/* 读取上一次硬件异常现场（实现在 stm32g4xx_it.c） */
void Fault_GetRecord(uint32_t *count, uint32_t *pc, uint32_t *cfsr,
                     uint32_t *hfsr, uint32_t *sp, uint32_t *state);

#endif


