#ifndef __ENCODER_PID_H
#define __ENCODER_PID_H

#include "zf_common_headfile.h"

/* ==================== 位置环 PID 参数（可在线调试修改） ==================== */
/*
 * 编码器参数：MG513X 电机，13线 × 4倍频 = 52 脉冲/电机转，减速比 1:28
 * 输出轴 1 转 = 52 × 28 = 1456 编码器脉冲
 * 注意：Motor1 使用软件 2× 解码（26/电机转），Motor2 使用硬件 4×（52/电机转）
 *
 * 调用周期：应在定时中断中周期调用（如 5ms/10ms）
 * 位置单位：编码器脉冲计数值（MotorX_GetPosition() 返回值）
 *
 * 注意：位置环和速度环不要同时使能，先分开单独调试！
 */

extern float Encoder1_Kp;   /* 位置环比例系数 */
extern float Encoder1_Ki;   /* 位置环积分系数 */
extern float Encoder1_Kd;   /* 位置环微分系数 */

extern float Encoder2_Kp;   /* 同上，Motor2 独立参数 */
extern float Encoder2_Ki;
extern float Encoder2_Kd;

/* ==================== 输出限幅 ==================== */
#define POS_PID_OUT_MAX     ((float)10000.0f)   /* PWM 最大占空比 */
#define POS_PID_OUT_MIN     ((float)-10000.0f)  /* PWM 最小占空比 */
#define POS_PID_I_MAX       ((float)3000.0f)    /* 积分上限（抗饱和） */

/* ==================== 位置环 PID 接口 ==================== */
void  Encoder1_PosPID_Init(void);                  /* 清零积分和历史位置 */
int16 Encoder1_PosPID(int32 target_pos);           /* 位置闭环，返回 PWM 输出 */

void  Encoder2_PosPID_Init(void);
int16 Encoder2_PosPID(int32 target_pos);

/* ==================== 辅助函数 ==================== */
void  Encoder_ClearAll(void);                      /* 两路编码器同时清零，初始化位置环前调用 */

#endif
