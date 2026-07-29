/*********************************************************************************************************************
 * NRF24L01+ / SI24R1 2.4G 无线收发模块驱动（软件 SPI — 逐飞库 GPIO 位操作）
 *
 * 适用平台          TI MSPM0G3507（天猛星）
 * 开发环境          Keil MDK 5.37+
 * 依赖              逐飞库（zf_common_headfile.h / zf_driver_gpio）
 *
 * ==================== 接线说明 ====================
 *   NRF24L01+模块              MSPM0G3507
 *   VCC            ---------  3.3V（绝对不能接 5V！）
 *   GND            ---------  GND
 *   SCK            ---------  PB23  (SPI 时钟，软件模拟)
 *   MOSI           ---------  PB12  (主机输出→从机输入)
 *   MISO           ---------  PB27  (从机输出→主机输入)
 *   CSN            ---------  PB5   (SPI 片选，低有效)
 *   CE             ---------  PB13  (收发使能，高=工作)
 *   IRQ            ---------  (可选，本驱动用 STATUS 寄存器轮询，不接)
 *
 * SPI 模式：Mode 0 (CPOL=0, CPHA=0)，MSB first，软件模拟 ≤2MHz
 *
 * ==================== 使用示例 ====================
 *   #include "NRF24L01.h"
 *
 *   // ---- 发送端 ----  // ---- 接收端 ----
 *   NRF24L01_Init();                  NRF24L01_Init();
 *   NRF24L01_TXMode();                NRF24L01_RXMode();
 *                                      uint8_t pipe;
 *   uint8_t tx[32] = "Hello";         uint8_t rx[32];
 *   NRF24L01_Send(tx, 5);             if (NRF24L01_DataReady(&pipe))
 *   if (NRF24L01_TXDone()) {          {
 *       // 发送成功                    NRF24L01_ReadPayload(rx, 32);
 *   }                                  }
 ********************************************************************************************************************/

#ifndef __NRF24L01_H
#define __NRF24L01_H

#include <stdint.h>

/* ==================== NRF24L01+ SPI 命令 ==================== */
#define NRF24_CMD_R_REGISTER        0x00        /* 读寄存器：000A AAAA，低5位=寄存器地址 */
#define NRF24_CMD_W_REGISTER        0x20        /* 写寄存器：001A AAAA */
#define NRF24_CMD_R_RX_PAYLOAD      0x61        /* 读 RX FIFO 有效载荷 */
#define NRF24_CMD_W_TX_PAYLOAD      0xA0        /* 写 TX FIFO 有效载荷 */
#define NRF24_CMD_R_RX_PL_WID       0x60        /* 读 RX FIFO 顶部载荷宽度（需 DYNPD） */
#define NRF24_CMD_FLUSH_TX          0xE1        /* 清空 TX FIFO */
#define NRF24_CMD_FLUSH_RX          0xE2        /* 清空 RX FIFO */
#define NRF24_CMD_NOP               0xFF        /* 空操作（用于读 STATUS 寄存器） */

/* ==================== NRF24L01+ 寄存器地址 ==================== */
#define NRF24_REG_CONFIG            0x00        /* 配置：CRC/电源/收发模式/中断屏蔽 */
#define NRF24_REG_EN_AA             0x01        /* 自动应答使能（按通道） */
#define NRF24_REG_EN_RXADDR         0x02        /* 接收通道使能 */
#define NRF24_REG_SETUP_AW          0x03        /* 地址宽度：01=3字节 10=4字节 11=5字节 */
#define NRF24_REG_SETUP_RETR        0x04        /* 自动重发：延时+次数 */
#define NRF24_REG_RF_CH             0x05        /* 射频信道：2400 + CH MHz */
#define NRF24_REG_RF_SETUP          0x06        /* 射频参数：速率+功率 */
#define NRF24_REG_STATUS            0x07        /* 状态寄存器：中断标志+RX通道号 */
#define NRF24_REG_OBSERVE_TX        0x08        /* 发送观察：丢包计数+重发计数 */
#define NRF24_REG_RPD               0x09        /* 接收功率检测（RSSI 近似） */
#define NRF24_REG_RX_ADDR_P0        0x0A        /* 接收地址 通道0（5字节） */
#define NRF24_REG_RX_ADDR_P1        0x0B        /* 接收地址 通道1（5字节） */
#define NRF24_REG_RX_ADDR_P2        0x0C        /* 接收地址 通道2（仅低字节） */
#define NRF24_REG_RX_ADDR_P3        0x0D        /* 接收地址 通道3（仅低字节） */
#define NRF24_REG_RX_ADDR_P4        0x0E        /* 接收地址 通道4（仅低字节） */
#define NRF24_REG_RX_ADDR_P5        0x0F        /* 接收地址 通道5（仅低字节） */
#define NRF24_REG_TX_ADDR           0x10        /* 发送地址（5字节） */
#define NRF24_REG_RX_PW_P0          0x11        /* 接收有效载荷宽度 通道0 */
#define NRF24_REG_RX_PW_P1          0x12        /* 接收有效载荷宽度 通道1 */
#define NRF24_REG_RX_PW_P2          0x13        /* 接收有效载荷宽度 通道2 */
#define NRF24_REG_RX_PW_P3          0x14        /* 接收有效载荷宽度 通道3 */
#define NRF24_REG_RX_PW_P4          0x15        /* 接收有效载荷宽度 通道4 */
#define NRF24_REG_RX_PW_P5          0x16        /* 接收有效载荷宽度 通道5 */
#define NRF24_REG_FIFO_STATUS       0x17        /* FIFO 状态 */
#define NRF24_REG_DYNPD             0x1C        /* 动态载荷使能（增强型 nRF24L01+ 功能） */
#define NRF24_REG_FEATURE           0x1D        /* 功能寄存器：动态载荷/ACK载荷 */

/* ==================== STATUS 寄存器位定义 ==================== */
#define NRF24_STATUS_RX_DR          0x40        /* 接收完成中断 */
#define NRF24_STATUS_TX_DS          0x20        /* 发送完成中断 */
#define NRF24_STATUS_MAX_RT         0x10        /* 达到最大重发次数中断 */
#define NRF24_STATUS_RX_P_NO_MASK   0x0E        /* RX 通道号掩码（bit3:1） */
#define NRF24_STATUS_TX_FULL        0x01        /* TX FIFO 满 */
#define NRF24_STATUS_CLEAR_MASK     (NRF24_STATUS_RX_DR | NRF24_STATUS_TX_DS | NRF24_STATUS_MAX_RT)

/* ==================== 地址与载荷配置 ==================== */
#define NRF24_ADDR_WIDTH            5           /* 地址宽度：5 字节 */
#define NRF24_PAYLOAD_WIDTH         32          /* 每包载荷：32 字节（最大） */
#define NRF24_TX_ADDR               {0xE7, 0xE7, 0xE7, 0xE7, 0xE7}  /* 发送/接收地址（可改） */
#define NRF24_RX_ADDR_P0            {0xE7, 0xE7, 0xE7, 0xE7, 0xE7}  /* 通道0 地址（同 TX） */

/* ==================== 对外接口函数 ---- 初始化与模式 ==================== */
void    NRF24L01_Init(void);                                                 /* 初始化模块（GPIO + 寄存器配置） */
void    NRF24L01_TXMode(void);                                               /* 切换为发送模式 */
void    NRF24L01_RXMode(void);                                               /* 切换为接收模式 */

/* ==================== 对外接口函数 ---- 发送 ==================== */
uint8_t NRF24L01_Send(const uint8_t *data, uint8_t len);                    /* 发送一包数据，len≤32，返回0成功 */
uint8_t NRF24L01_TXDone(void);                                               /* 查询发送是否完成（TX FIFO 空 + TX_DS 置位） */

/* ==================== 对外接口函数 ---- 接收 ==================== */
uint8_t NRF24L01_DataReady(uint8_t *pipe);                                   /* 查询是否有收到数据，pipe 返回通道号 */
void    NRF24L01_ReadPayload(uint8_t *data, uint8_t len);                   /* 读取已收到的载荷数据 */
uint8_t NRF24L01_GetPayloadWidth(void);                                      /* 读取 RX FIFO 顶部载荷实际宽度（需 DYNPD） */

/* ==================== 对外接口函数 ---- FIFO 操作 ==================== */
void    NRF24L01_FlushTX(void);                                               /* 清空 TX FIFO */
void    NRF24L01_FlushRX(void);                                               /* 清空 RX FIFO */

/* ==================== 对外接口函数 ---- 底层与诊断 ==================== */
uint8_t NRF24L01_ReadReg(uint8_t reg);                                       /* 读单个寄存器 */
void    NRF24L01_WriteReg(uint8_t reg, uint8_t data);                       /* 写单个寄存器 */
void    NRF24L01_ReadRegs(uint8_t reg, uint8_t *buf, uint8_t len);          /* 连续读多个寄存器 */
void    NRF24L01_WriteRegs(uint8_t reg, const uint8_t *buf, uint8_t len);   /* 连续写多个寄存器 */
uint8_t NRF24L01_GetStatus(void);                                            /* 读 STATUS 寄存器 */

#endif
