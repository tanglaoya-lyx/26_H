/*********************************************************************************************************************
 * HC-12 433MHz 无线串口透传模块驱动
 *
 * 模块简介：
 *   HC-12 是基于 SI4463 芯片的 433MHz 无线串口模块，内置 MCU 封装了所有无线协议，
 *   对外表现为一个"无线串口线"——串口写什么，远端就收到什么，无需关心底层无线细节。
 *
 * 硬件接线（模块 → MCU）：
 *   HC-12 VCC  → 3.3V（模块峰值电流 ~200mA，建议 VCC-GND 间并联 100μF 电解电容）
 *   HC-12 GND  → GND
 *   HC-12 RXD  → PA23（MCU 的 TX → 模块的 RX）
 *   HC-12 TXD  → PA24（模块的 TX → MCU 的 RX）
 *   HC-12 SET  → 悬空（内部 10kΩ 上拉 = 透传模式。不需要 AT 命令模式）
 *
 * 注意事项：
 *   1. 两个 HC-12 模块通信时，信道、波特率、工作模式必须完全一致（出厂默认 FU3/CH001/9600）
 *   2. 模块间不需要任何物理连接，上电即自动组网（同信道同参数即可）
 *   3. 不要用 MCU 的 IO 口直接给模块供电，发射时峰值电流很大
 *   4. 虽然是 433MHz 频段，室内金属物体会严重影响通信距离
 *
 * 使用示例：
 *   #include "HC12.h"
 *
 *   // ---- 发送端 ----
 *   HC12_Init();
 *   HC12_SendString("Hello");
 *
 *   // ---- 接收端 ----
 *   HC12_Init();
 *   uint8_t pipe;
 *   if (HC12_DataReady()) {
 *       uint8_t ch = HC12_ReadByte();
 *   }
 ********************************************************************************************************************/

#ifndef __HC12_H
#define __HC12_H

#include <stdint.h>

/* ==================== 串口配置 ====================
 * UART2, 9600bps, 8N1
 * 与 HC-12 出厂默认波特率一致 */
#define HC12_UART_INDEX         UART_2
#define HC12_UART_BAUD          9600
#define HC12_TX_PIN             UART2_TX_A23    /* PA23 → HC-12 RXD */
#define HC12_RX_PIN             UART2_RX_A24    /* PA24 ← HC-12 TXD */
#define HC12_BUFFER_SIZE        128             /* RX 环形缓冲区大小 */

/* ==================== 对外接口函数 ==================== */

void    HC12_Init(void);                                                /* 初始化模块（UART + 中断接收） */
void    HC12_SendByte(uint8_t data);                                    /* 发送单个字节 */
void    HC12_SendBuf(const uint8_t *buf, uint16_t len);                 /* 发送数据块 */
void    HC12_SendString(const char *str);                               /* 发送字符串 */

uint8_t HC12_DataReady(void);                                           /* 查询 RX 缓冲区是否有数据，返回可读字节数 */
uint8_t HC12_ReadByte(void);                                            /* 从 RX 缓冲区读一个字节（需先确认有数据） */
uint16_t HC12_ReadBuf(uint8_t *buf, uint16_t max_len);                  /* 从 RX 缓冲区读多个字节，返回实际读取数 */

#endif
