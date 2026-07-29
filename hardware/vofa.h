/*********************************************************************************************************************
 * VOFA+ 上位机串口调参模块（FireWater + JustFloat 双协议 + 双向命令解析）
 *
 * 适用平台          TI MSPM0G3507（天猛星）
 * 开发环境          Keil MDK 5.37+
 * 依赖              逐飞库（zf_common_headfile.h）、zf_driver_uart
 *
 * ==================== 模块说明 ====================
 * VOFA+ 是免安装的串口波形显示与调参上位机，支持三种数据引擎：
 *   1. FireWater —— CSV 文本流协议，类似 printf，简单直观，适合低频场景
 *   2. JustFloat —— 小端浮点数组二进制协议，效率高，适合高频多通道场景
 *   3. RawData   —— 原始数据透传，同普通串口助手
 *
 * 本模块同时支持：
 *   - 上行（MCU→PC）：FireWater / JustFloat 两种协议发送数据波形
 *   - 下行（PC→MCU）：接收并解析 VOFA+ 发送的调参命令（如 "Kp=1.5!"）
 *
 * ==================== 接线说明 ====================
 * 默认复用 debug 串口 (UART_0, PA10-TX / PA11-RX, 115200bps)
 * 需与 VOFA+ 绑定同一个 COM 口。若与其他 printf 输出冲突，
 * 可修改下方 VOFA_UART_INDEX 切换串口。
 *
 * ==================== Keil 添加步骤 ====================
 * 1. 将 vofa.c / vofa.h 复制到工程 hardware 目录
 * 2. Project 窗口右键分组 -> Add Existing Files -> 添加 vofa.c
 * 3. 魔术棒 -> C/C++ -> Include Paths 中添加 vofa.h 所在路径
 *
 * ==================== 使用示例 ====================
 *
 *   例1：FireWater 协议发送四通道波形数据（5ms 中断中调用）
 *   --------
 *   // 在 PIT 5ms 回调中：
 *   float ch[4];
 *   ch[0] = actual_speed;      // 通道0：实际速度
 *   ch[1] = target_speed;      // 通道1：目标速度
 *   ch[2] = pid_output;        // 通道2：PID 输出
 *   ch[3] = mpu_att.Yaw;       // 通道3：偏航角
 *   VOFA_SendFireWater("pid", ch, 4);
 *
 *   例2：JustFloat 协议发送六通道高频数据
 *   --------
 *   float ch[6];
 *   ch[0] = gx; ch[1] = gy; ch[2] = gz;        // 三轴角速度
 *   ch[3] = ax; ch[4] = ay; ch[5] = az;        // 三轴加速度
 *   VOFA_SendJustFloat(ch, 6);
 *
 *   例3：注册可调参数，配合 VOFA+ 控件实现实时调参
 *   --------
 *   // 初始化阶段：
 *   VOFA_RegisterParam("Kp",   &Kp,   VOFA_PARAM_FLOAT, NULL);
 *   VOFA_RegisterParam("Kd",   &Kd,   VOFA_PARAM_FLOAT, NULL);
 *   VOFA_RegisterParam("base", &base_speed, VOFA_PARAM_INT, NULL);
 *
 *   // 主循环中周期性调用（如 25ms 中断）：
 *   VOFA_ProcessCommands();
 *
 *   // 然后在 VOFA+ 左侧栏添加命令（Str 模式）：
 *   //   Kp=%.2f!   绑定到滑动条 [0, 200]
 *   //   Kd=%.2f!    绑定到滑动条 [0, 50]
 *   //   base=%d!   绑定到滑动条 [500, 3000]
 *   // 拖动控件即可实时修改 MCU 端变量
 *
 ********************************************************************************************************************/

#ifndef __VOFA_H
#define __VOFA_H

#include "zf_common_headfile.h"

/* ==================== VOFA UART 配置（可按需修改） ==================== */
#define VOFA_UART_INDEX             UART_0                  /* 串口号，默认复用 debug 串口 */
#define VOFA_UART_BAUDRATE          115200                  /* 波特率，与 VOFA+ 端保持一致 */
#define VOFA_UART_TX_PIN            UART0_TX_A10            /* TX 引脚 */
#define VOFA_UART_RX_PIN            UART0_RX_A11            /* RX 引脚 */

/* ---- 若复用 debug 串口（VOFA_UART_INDEX == UART_0 且 DEBUG_UART_INDEX == UART_0）----
 * 则不再重复初始化串口硬件，仅开启 RX 中断接收调参命令。
 * 若使用独立串口，则内部自动调用 uart_init() 初始化。 */
#define VOFA_SHARE_DEBUG_UART       (VOFA_UART_INDEX == UART_0)

/* ==================== 协议选择（可动态切换） ==================== */
typedef enum
{
    VOFA_PROTOCOL_FIREWATER = 0,        /* CSV 文本流，printf 风格             */
    VOFA_PROTOCOL_JUSTFLOAT = 1,        /* 小端浮点数组，高效二进制协议       */
} vofa_protocol_enum;

/* ==================== 参数类型枚举 ==================== */
typedef enum
{
    VOFA_PARAM_FLOAT = 0,               /* float 类型变量 */
    VOFA_PARAM_INT   = 1,               /* int   类型变量 */
    VOFA_PARAM_INT16 = 2,               /* int16 类型变量 */
    VOFA_PARAM_UINT32= 3,               /* uint32 类型变量 */
} vofa_param_type_enum;

/* ==================== JustFloat 帧尾 ====================
 * 4 字节固定帧尾 {0x00, 0x00, 0x80, 0x7f}，即 IEEE 754 正无穷大 (0x7F800000)
 * JustFloat 引擎通过识别此帧尾来界定每一帧数据的边界 */
#define VOFA_JUSTFLOAT_TAIL            {0x00, 0x00, 0x80, 0x7f}
#define VOFA_JUSTFLOAT_TAIL_LEN        4                                   /* 帧尾始终占 4 字节 */

/* JustFloat 数据帧最大通道数（每通道 4 字节 float）*/
#define VOFA_JUSTFLOAT_MAX_CH          16                                  /* 可根据需要增大 */

/* ==================== 命令接收缓冲区配置 ==================== */
#define VOFA_CMD_BUF_SIZE              128                                 /* 接收缓冲区大小（字节） */
#define VOFA_CMD_TERMINATOR            '!'                                 /* 命令结束符，VOFA+ 端每条命令以此结尾 */
#define VOFA_MAX_PARAM_COUNT           20                                  /* 最大可注册参数个数 */
#define VOFA_PARAM_NAME_MAX            16                                  /* 参数名最大长度 */

/* ==================== 可调参数注册结构体 ==================== */
typedef struct
{
    char name[VOFA_PARAM_NAME_MAX];                     /* 参数名，如 "Kp"、"Kd"、"base_speed"  */
    void *ptr;                                          /* 参数变量指针                         */
    vofa_param_type_enum type;                          /* 参数类型（float / int / int16 ...）   */
    void (*on_change)(void);                            /* 参数变更回调，可为 NULL               */
} vofa_param_t;

/* ==================== 对外接口函数 ---- 初始化与配置 ==================== */

/*********************************************************************************************************************
 * 函 数 名：VOFA_Init
 * 功    能：初始化 VOFA 串口通信（若复用 debug 串口则仅开启 RX 中断）
 * 说    明：调用本函数前需确保系统时钟已初始化（clock_init 已执行）
 *         若 VOFA_SHARE_DEBUG_UART = 1，要求调用前已执行 debug_init()
 ********************************************************************************************************************/
void VOFA_Init(void);

/*********************************************************************************************************************
 * 函 数 名：VOFA_SetProtocol
 * 功    能：动态切换 VOFA+ 数据发送协议
 * 参    数：proto  VOFA_PROTOCOL_FIREWATER 或 VOFA_PROTOCOL_JUSTFLOAT
 * 说    明：可在运行时随意切换，如按键触发切换协议
 ********************************************************************************************************************/
void VOFA_SetProtocol(vofa_protocol_enum proto);

/*********************************************************************************************************************
 * 函 数 名：VOFA_GetProtocol
 * 功    能：获取当前使用的协议
 * 返 回 值：vofa_protocol_enum
 ********************************************************************************************************************/
vofa_protocol_enum VOFA_GetProtocol(void);

/* ==================== 对外接口函数 ---- 上行数据发送（MCU → PC） ==================== */

/*********************************************************************************************************************
 * 函 数 名：VOFA_SendFireWater
 * 功    能：以 FireWater 协议（CSV 文本）发送多通道数据
 * 参    数：label   通道标签（可为空串 "" 或 NULL 表示无前缀）
 *          data    浮点数据数组指针
 *          count   通道个数（建议 ≤10，若 >10 建议换 JustFloat）
 * 使用示例：
 *   float ch[3] = {1.2f, 3.4f, 5.6f};
 *   VOFA_SendFireWater("sensor", ch, 3);
 *   发送内容: "sensor:1.200,3.400,5.600\n"
 ********************************************************************************************************************/
void VOFA_SendFireWater(const char *label, const float *data, uint8_t count);

/*********************************************************************************************************************
 * 函 数 名：VOFA_SendJustFloat
 * 功    能：以 JustFloat 协议（小端浮点数组）发送多通道数据
 * 参    数：data    浮点数据数组指针
 *          count   通道个数（≤ VOFA_JUSTFLOAT_MAX_CH）
 * 说    明：每帧 = count×4 字节数据 + 4 字节帧尾
 *         VOFA+ 端需选择 JustFloat 引擎。
 *         高频场景建议配合 DMA 发送（本实现为阻塞式，80MHz 下 10 通道约 20us）
 * 使用示例：
 *   float ch[4] = {1.1f, 2.2f, 3.3f, 4.4f};
 *   VOFA_SendJustFloat(ch, 4);
 ********************************************************************************************************************/
void VOFA_SendJustFloat(const float *data, uint8_t count);

/*********************************************************************************************************************
 * 函 数 名：VOFA_SendJustFloatRaw
 * 功    能：以 JustFloat 协议发送原始字节数组（用户自行打包浮点数据的场景）
 * 参    数：raw_data   原始字节数组指针（小端 float 序列）
 *          byte_len   数据字节长度（= 通道数 × 4，不含帧尾）
 * 说    明：帧尾自动追加，raw_data 应为已编码的小端浮点序列
 ********************************************************************************************************************/
void VOFA_SendJustFloatRaw(const uint8_t *raw_data, uint8_t byte_len);

/* ==================== 对外接口函数 ---- 下行命令接收（PC → MCU） ==================== */

/*********************************************************************************************************************
 * 函 数 名：VOFA_RegisterParam
 * 功    能：注册一个可调参数，使其可被 VOFA+ 上位机通过串口命令远程修改
 * 参    数：name          参数名（不含 '=' 和 '!'），如 "Kp"、"Kd"
 *          ptr           参数变量地址
 *          type          参数类型
 *          on_change     参数变更后回调（可为 NULL）
 * 返 回 值：0=成功  1=失败（参数表已满或 name 重名）
 * 说    明：注册后，VOFA+ 发送 "Kp=1.5!" 即可自动将 *ptr 修改为 1.5
 *         若 on_change 非空，修改后自动调用一次
 * 使用示例：
 *   VOFA_RegisterParam("Kp", &Kp, VOFA_PARAM_FLOAT, NULL);
 ********************************************************************************************************************/
uint8_t VOFA_RegisterParam(const char *name, void *ptr, vofa_param_type_enum type, void (*on_change)(void));

/*********************************************************************************************************************
 * 函 数 名：VOFA_UnregisterParam
 * 功    能：注销一个已注册的可调参数
 * 参    数：name  参数名
 ********************************************************************************************************************/
void VOFA_UnregisterParam(const char *name);

/*********************************************************************************************************************
 * 函 数 名：VOFA_ProcessCommands
 * 功    能：检查串口接收缓冲区，解析并执行 VOFA+ 下发的调参命令
 * 说    明：需周期性调用（建议放在 25ms 或 10ms 定时中断中）
 *         命令格式: "name=value!"  如 "Kp=25.5!"、"speed=1500!"
 *         支持多条命令拼接: "Kp=1.0!Kd=0.5!" 会依次执行
 * 使用示例：
 *   // 在主循环或定时中断中：
 *   VOFA_ProcessCommands();
 ********************************************************************************************************************/
void VOFA_ProcessCommands(void);

/*********************************************************************************************************************
 * 函 数 名：VOFA_SendParamList
 * 功    能：将所有已注册的参数名及当前值一次性发送到 VOFA+
 * 说    明：便于在 VOFA+ 端查看当前所有参数值（发送为 FireWater 格式）
 *         格式: "params: Kp=25.00, Kd=2.00, base=1800\n"
 * 使用示例：
 *   // 接收到某个特殊命令（如 "list!"）时调用
 *   VOFA_SendParamList();
 ********************************************************************************************************************/
void VOFA_SendParamList(void);

/* ==================== 对外接口函数 ---- ISR 级中断回调（供 isr.c 调用） ==================== */

/*********************************************************************************************************************
 * 函 数 名：vofa_uart_rx_handler
 * 功    能：UART RX 中断回调处理函数（需在 isr.c 对应 UARTx_IRQHandler 的 RX 分支中调用）
 * 说    明：从 VOFA 配置的 UART 硬件读取一个字节并送入命令环形缓冲区
 *         复用 debug 串口时无需调用（数据通过 debug_interrupr_handler → debug_fifo 流入）
 * 使用示例（isr.c 中 UART1_IRQHandler RX 分支添加）：
 *   case DL_UART_IIDX_RX:
 *       vofa_uart_rx_handler();
 *       break;
 ********************************************************************************************************************/
void vofa_uart_rx_handler(void);

#endif
