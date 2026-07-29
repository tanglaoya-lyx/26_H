#ifndef __MOTOR_PID_H
#define __MOTOR_PID_H

#include "zf_common_headfile.h"

/* ==================== 速度环 PID 参数（可在线调试修改） ==================== */
/*
 * 编码器参数：MG513X 电机，13线编码器，减速比 1:28
 * Motor2(硬件 QEI)：输出轴 1 转 = 52 × 28 = 1456 编码器脉冲
 * Motor1(软件 2×)：输出轴 1 转 = 26 × 28 = 728 编码器脉冲
 *
 * 调用周期：应在定时中断中周期调用（如 5ms/10ms）
 * 速度单位：编码器脉冲增量 / 控制周期（Motor1_GetSpeed() 返回值）
 */

extern float Motor1_Kp;     /* 速度环比例系数 */
extern float Motor1_Ki;     /* 速度环积分系数 */
extern float Motor1_Kd;     /* 速度环微分系数（通常置0，PI即可） */

extern float Motor2_Kp;     /* 同上，Motor2 独立参数 */
extern float Motor2_Ki;
extern float Motor2_Kd;

/* ==================== 输出限幅 ==================== */
#define SPEED_PID_OUT_MAX    ((float)10000.0f)   /* PWM 最大占空比 */
#define SPEED_PID_OUT_MIN    ((float)-10000.0f)  /* PWM 最小占空比 */
#define SPEED_PID_I_MAX      ((float)3000.0f)    /* 积分上限（抗饱和） */

/* ==================== 速度环 PID 接口 ==================== */
extern int16 Motor1_ActualSpeed;    /* 供外部读取的实际速度（脉冲增量/周期） */
extern int16 Motor2_ActualSpeed;

void  Motor1_SpeedPID_Init(void);                   /* 清零积分和历史误差 */
int16 Motor1_SpeedPID(int16 target_speed);          /* 速度闭环，返回 PWM 输出 */

void  Motor2_SpeedPID_Init(void);
int16 Motor2_SpeedPID(int16 target_speed);

#endif
