/*********************************************************************************************************************
 * 42BL382.0-23A 步进电机驱动模块（DCC-100V3 驱动板）
 *
 * 适用平台          TI MSPM0G3507（天猛星）
 * 开发环境          Keil MDK 5.37+
 * 依赖              逐飞库 zf_driver_gpio / DL_TimerG
 *
 * ==================== 接线说明 ====================
 *   DCC-100V3模块   MSPM0G3507     IOMUX编号         说明
 *   GND        ---  GND                              必须共地
 *   RST        ---  PB12           IOMUX_PINCM29     复位（高有效=正常工作）
 *   SLP        ---  PB13           IOMUX_PINCM30     睡眠（高有效=唤醒）
 *   DCY        ---  PB23           IOMUX_PINCM51     衰减模式（高=快衰减，低=慢衰减）
 *   DIR        ---  PB26           IOMUX_PINCM57     方向（高=CCW，低=CW）
 *   PWM/STEP   ---  PB27           IOMUX_PINCM58     步进脉冲（TIMG6_CCP1，AF4）
 *
 *   电机端:
 *   DCC-100V3 A+/A-/B+/B- 接 42BL382.0-23A 步进电机四线
 *
 * ==================== 电机参数 ====================
 *   型号              42BL382.0-23A
 *   基本步距角        1.8° （200 步/转）
 *   微步细分          32 （DCC-100V3 模块默认）
 *   每转脉冲数        6400 （200 × 32）
 *   每脉冲角度        0.05625° （360° / 6400）
 *   输入电压          12V ~ 24V（推荐 12V）
 *
 * ==================== 使用示例 ====================
 *   #include "42BL.h"
 *
 *   StepMotor_Init();
 *   StepMotor_SetDir(STEPMOTOR_DIR_CW);
 *   StepMotor_SetSpeed(60.0f);        // 60°/秒
 *   StepMotor_RotateAngle(90.0f);     // 正转 90°
 *   while (StepMotor_IsRunning());    // 等待转完
 *
 *   StepMotor_SetDir(STEPMOTOR_DIR_CCW);
 *   StepMotor_RotateAngle(45.0f);     // 反转 45°
 *
 *   // 连续旋转模式
 *   StepMotor_Start();                // 开始连续旋转
 *   system_delay_ms(2000);
 *   StepMotor_Stop();                 // 停止
 ********************************************************************************************************************/

#ifndef __42BL_H
#define __42BL_H

#include "zf_common_headfile.h"

/* ==================== 电机参数宏 ==================== */
#define STEPMOTOR_DEG_PER_PULSE  (0.05625f)          /* 每脉冲角度（度） */
#define STEPMOTOR_PULSES_PER_REV (6400u)              /* 每转脉冲数 */
#define STEPMOTOR_STEP_ANGLE     (1.8f)               /* 基本步距角（度） */
#define STEPMOTOR_MICROSTEP      (32u)                /* 微步细分数 */

/* ==================== 速度限幅（°/s）==================== */
#define STEPMOTOR_MIN_SPEED_DPS  (2.0f)               /* 最低速度（°/秒） */
#define STEPMOTOR_MAX_SPEED_DPS  (360.0f)             /* 最高速度（°/秒） */
#define STEPMOTOR_DEFAULT_SPEED  (60.0f)              /* 默认速度（°/秒） */

/* ==================== 方向定义 ==================== */
#define STEPMOTOR_DIR_CW         (0u)                 /* 正转（顺时针） */
#define STEPMOTOR_DIR_CCW        (1u)                 /* 反转（逆时针） */

/* ==================== 衰减模式（DCY 引脚电平）==================== */
#define STEPMOTOR_DECAY_FAST     (1u)                 /* 快衰减（高速用，噪音大） */
#define STEPMOTOR_DECAY_SLOW     (0u)                 /* 慢衰减（低速静音） */

/* ==================== 对 外 接 口 函 数 ==================== */

/* ---- 初始化 ---- */
void StepMotor_Init(void);
/* 功能：初始化 DCC-100V3 模块：拉高 RST/SLP、配置 DCY/衰减模式、
 *       使能 TIMG6 硬件 PWM 输出（PB27）并开启 LOAD 中断
 *       调用本函数后电机处于停止状态，默认方向 CW、速度 60°/s */

/* ---- 方向控制 ---- */
void StepMotor_SetDir(uint8_t dir);
/* 参数：dir — STEPMOTOR_DIR_CW(0) 正转 / STEPMOTOR_DIR_CCW(1) 反转
 * 说明：可在运行中随时切换方向 */

/* ---- 速度控制 ---- */
void StepMotor_SetSpeed(float deg_per_sec);
/* 参数：deg_per_sec — 目标角速度（°/秒），范围 2.0 ~ 360.0
 * 说明：在 Start() 或 RotateAngle() 之前调用；
 *       PWM 频率 = 角速度 / 0.05625°，由 TIMG6 硬件自动生成 */

/* ---- 衰减模式 ---- */
void StepMotor_SetDecay(uint8_t decay);
/* 参数：decay — STEPMOTOR_DECAY_FAST(1) 或 STEPMOTOR_DECAY_SLOW(0)
 * 说明：高速(>120°/s)建议快衰减，低速建议慢衰减（静音） */

/* ---- 角度旋转（非阻塞）---- */
void StepMotor_RotateAngle(float angle_deg);
/* 参数：angle_deg — 目标角度（度），>0 为当前方向，<0 为反方向
 * 说明：非阻塞调用，内部计算所需脉冲数 → 启动 TIMG6 → ISR 自动停机
 *       配合 StepMotor_IsRunning() 轮询判断是否旋转完毕
 * 示例：StepMotor_RotateAngle(90.0f); while(StepMotor_IsRunning()); */

/* ---- 连续旋转 ---- */
void StepMotor_Start(void);
/* 功能：启动连续旋转（不自动停止）
 * 说明：必须先调用 SetSpeed() + SetDir()；配合 Stop() 停止 */

void StepMotor_Stop(void);
/* 功能：停止 PWM 输出，电机保持当前角度（不断电锁轴） */

void StepMotor_EmergencyStop(void);
/* 功能：紧急停止并拉低 SLP/RST 进入休眠，电机失电（不锁轴） */

/* ---- 状态查询 ---- */
uint8_t  StepMotor_IsRunning(void);
/* 返回值：1 = 正在旋转，0 = 已停止 */

uint32_t StepMotor_GetRemainingPulses(void);
/* 返回值：当前剩余脉冲数（RotateAngle 模式下有效） */

/* ---- 中断服务（由 isr.c 的 TIMG6_IRQHandler 调用）---- */
void StepMotor_TIM_ISR(void);

#endif
