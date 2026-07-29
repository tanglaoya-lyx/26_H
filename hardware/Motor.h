/*********************************************************************************************************************
 * 带编码器AB相直流电机驱动模块（基于 TB6612 + 正交编码器）
 *
 * 适用平台          TI MSPM0G3507（天猛星）
 * 开发环境          Keil MDK 5.37+
 * 依赖              TB6612（电机驱动）、TIM（编码器定时器）
 *
 * ==================== 接线说明 ====================
 *   Motor1（编码器 TIMG12，驱动接 TB6612 电机B 通道）:
 *     M1    ---  TB6612 BO1    (电机B输出1)
 *     M2    ---  TB6612 BO2    (电机B输出2)
 *     A相   ---  PA25          TIMG12_C1  编码器A信号
 *     B相   ---  PA14          TIMG12_C0  编码器B信号
 *
 *   Motor2（编码器 TIMG8，驱动接 TB6612 电机A 通道）:
 *     M3    ---  TB6612 AO2    (电机A输出2)
 *     M4    ---  TB6612 AO1    (电机A输出1)
 *     A相   ---  PA26          TIMG8_C0   编码器A信号
 *     B相   ---  PA27          TIMG8_C1   编码器B信号
 *
 *   Motor1 = TB6612 电机B通道 (BO1/BO2) + TIMG12 编码器
 *   Motor2 = TB6612 电机A通道 (AO1/AO2) + TIMG8  编码器
 *
 * ==================== 使用示例 ====================
 *   #include "Motor.h"
 *   Motor_Init();
 *   Motor1_SetSpeed(5000);          // Motor1 以50%占空比正转
 *   Motor2_SetSpeed(-3000);         // Motor2 以30%占空比反转
 *   int32 pos1 = Motor1_GetPosition();  // 读取Motor1编码器位置
 *   int32 spd2 = Motor2_GetSpeed();     // 读取Motor2速度(脉冲增量)
 ********************************************************************************************************************/

#ifndef __MOTOR_H
#define __MOTOR_H

#include "zf_common_headfile.h"

/* ==================== 速度/占空比范围 ==================== */
#define MOTOR_DUTY_MAX      (10000)             /* 最大占空比，与 TB6612_DUTY_MAX 一致 */

/* ==================== 对外接口函数 ==================== */

/* ---- 初始化 ---- */
void Motor_Init(void);                              /* 初始化所有电机（含TB6612和编码器定时器） */

/* ---- 速度控制（-10000 ~ +10000，正=正转，负=反转）---- */
void Motor1_SetSpeed(int16 speed);
void Motor2_SetSpeed(int16 speed);
void Motor_SetSpeed(int16 speed1, int16 speed2);     /* 同时设置两路电机速度 */

/* ---- 编码器位置读取 ---- */
int32 Motor1_GetPosition(void);                      /* 读取Motor1编码器当前计数值（位置） */
int32 Motor2_GetPosition(void);                      /* 读取Motor2编码器当前计数值（位置） */
void  Motor1_ClearPosition(void);                    /* 清零Motor1编码器位置 */
void  Motor2_ClearPosition(void);                    /* 清零Motor2编码器位置 */

/* ---- 编码器速度读取（增量，适合周期速度环）---- */
int32 Motor1_GetSpeed(void);                         /* 读取Motor1编码器增量（上次调用至今的变化量） */
int32 Motor2_GetSpeed(void);                         /* 读取Motor2编码器增量 */

/* ---- 停止 ---- */
void Motor_StopAll(void);                            /* 两路电机同时刹车 */

#endif
