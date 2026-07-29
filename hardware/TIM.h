/*********************************************************************************************************************
 * 编码器模块（TIMG8 硬件 QEI + PA25/PA14 软件正交解码）
 *
 * 适用平台          TI MSPM0G3507（天猛星）
 * 开发环境          Keil MDK 5.37+
 * 依赖              逐飞库 zf_driver_encoder / zf_driver_exti / zf_driver_gpio
 *
 * 说明：
 *   MSPM0G3507 的 PA25/PA14 在 IOMUX 表中没有 TIMG12 的功能码，
 *   TIMG12 在这颗芯片上无外部 I/O 引脚，无法使用硬件 QEI。
 *   Motor1 编码器改用软件正交解码：PA25(A相) 双边沿 EXTI 中断 + PA14(B相) 电平判断（2× 解码）。
 *   Motor2 编码器继续用逐飞库 encoder_quad_init() 配置 TIMG8 硬件 QEI（4× 解码）。
 *
 * ==================== 接线说明 ====================
 *   编码器1 (Motor1):  软件正交解码
 *       A相  ---  PA25           软件 EXTI 双边沿中断
 *       B相  ---  PA14           GPIO 输入电平读取
 *
 *   编码器2 (Motor2):  TIMG8 硬件 QEI
 *       A相  ---  PA26           TIMG8_C0  (AF4)
 *       B相  ---  PA27           TIMG8_C1  (AF4)
 *
 * ==================== 使用示例 ====================
 *   #include "TIM.h"
 *   TIM_Encoder12_Init();   // Motor1 软件编码器
 *   TIM_Encoder8_Init();    // Motor2 硬件 QEI 编码器
 ********************************************************************************************************************/

#ifndef __TIM_H
#define __TIM_H

#include "zf_common_headfile.h"

/* ==================== 对外接口函数 ==================== */
void TIM_Encoder12_Init(void);  /* 初始化 Motor1 编码器（PA25/PA14 软件正交解码） */
void TIM_Encoder8_Init(void);   /* 初始化 Motor2 编码器（TIMG8 硬件 QEI） */

/* 编码器计数值读取与清零（int32 避免 16 位溢出，与 CCS 工程一致） */
int32 TIM_Encoder12_GetCount(void);
void  TIM_Encoder12_ClearCount(void);

int32 TIM_Encoder8_GetCount(void);
void  TIM_Encoder8_ClearCount(void);

/* 自动增量读取（调用后自动更新基准，适合速度环周期读取） */
int32 TIM_Encoder12_GetDelta(void);
int32 TIM_Encoder8_GetDelta(void);

#endif
