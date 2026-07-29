/*********************************************************************************************************************
 * 位置环 PID
 *
 * 适用平台          TI MSPM0G3507（天猛星）
 * 依赖              Motor.h（电机驱动+编码器位置读取）
 *
 * 说明：
 *   - 左轮 = Motor1、Encoder1，右轮 = Motor2、Encoder2，两路独立可调
 *   - 输入 target_pos：目标位置，单位 = 编码器脉冲计数值
 *   - 反馈 current_pos：MotorX_GetPosition() 返回的编码器计数值
 *   - 输出：PWM 占空比 -10000 ~ +10000，直接写入电机
 *   - 应在定时中断中周期调用
 *   - 位置环和速度环不要同时使能！
 *
 * 编码器参数：
 *   MG513X 电机，13线编码器，减速比 1:28
 *   Motor2(硬件 QEI)：52 脉冲/电机转，输出轴 1 转 = 52 × 28 = 1456 脉冲
 *   Motor1(软件 2×)：26 脉冲/电机转，输出轴 1 转 = 26 × 28 = 728 脉冲
 *
 * 调参建议：
 *   1. 先设 Ki = Kd = 0，逐步加大 Kp 使电机能转到目标位置
 *   2. 如有超调震荡，减小 Kp 或加 Kd 阻尼
 *   3. 有稳态误差时加微量 Ki
 ********************************************************************************************************************/

#include "Encoder_PID.h"
#include "Motor.h"

/* ==================== PID 参数定义（初始值，运行时可在 main 中修改） ==================== */
float Encoder1_Kp = 0.01f;
float Encoder1_Ki = 0.00f;
float Encoder1_Kd = 0.00f;

float Encoder2_Kp = 0.01f;
float Encoder2_Ki = 0.00f;
float Encoder2_Kd = 0.00f;

/* ==================== PID 内部状态（静态变量，不暴露） ==================== */
static float  E1_Integral  = 0.0f;   /* Encoder1 积分累加 */
static int16  E1_LastPos   = 0;      /* Encoder1 上次位置（微分用） */

static float  E2_Integral  = 0.0f;   /* Encoder2 积分累加 */
static int16  E2_LastPos   = 0;      /* Encoder2 上次位置（微分用） */

/* ============================================================================
 * Encoder_ClearAll — 两路编码器同时清零（位置环启动前调用）
 * ============================================================================ */
void Encoder_ClearAll(void)
{
    Motor1_ClearPosition();
    Motor2_ClearPosition();
}

/* ============================================================================
 * Encoder1 位置环 PID
 * 输入：target_pos — 目标位置（编码器脉冲数）
 * 返回：实际输出的 PWM 值
 * ============================================================================ */
void Encoder1_PosPID_Init(void)
{
    E1_Integral = 0.0f;
    E1_LastPos  = 0;
    Motor1_ClearPosition();
}

int16 Encoder1_PosPID(int32 target_pos)
{
    int32  current_pos;     /* 当前位置反馈（int32 避免 int16 溢出） */
    int32  error;           /* 位置偏差 */
    float  p_term;          /* 比例项 */
    float  i_term;          /* 积分项 */
    float  d_term;          /* 微分项 */
    float  output;          /* PID 输出 */

    /* ---- 1. 读取当前位置 ---- */
    current_pos = (int32)Motor1_GetPosition();

    /* ---- 2. 计算偏差 ---- */
    error = target_pos - current_pos;

    /* ---- 3. 比例项 ---- */
    p_term = Encoder1_Kp * (float)error;

    /* ---- 4. 积分项（带抗饱和限幅）---- */
    E1_Integral += Encoder1_Ki * (float)error;
    if (E1_Integral > POS_PID_I_MAX) {
        E1_Integral = POS_PID_I_MAX;
    }
    if (E1_Integral < -POS_PID_I_MAX) {
        E1_Integral = -POS_PID_I_MAX;
    }
    i_term = E1_Integral;

    /* ---- 5. 微分项（基于位置变化率，增加阻尼）---- */
    d_term = Encoder1_Kd * (float)(current_pos - E1_LastPos);
    E1_LastPos = (int16)current_pos;

    /* ---- 6. 合成输出并限幅 ---- */
    output = p_term + i_term - d_term;
    if (output > POS_PID_OUT_MAX) {
        output = POS_PID_OUT_MAX;
    }
    if (output < POS_PID_OUT_MIN) {
        output = POS_PID_OUT_MIN;
    }

    /* ---- 7. 写入电机 ---- */
    Motor1_SetSpeed((int16)output);
    return (int16)output;
}

/* ============================================================================
 * Encoder2 位置环 PID（与 Encoder1 完全对称）
 * ============================================================================ */
void Encoder2_PosPID_Init(void)
{
    E2_Integral = 0.0f;
    E2_LastPos  = 0;
    Motor2_ClearPosition();
}

int16 Encoder2_PosPID(int32 target_pos)
{
    int32  current_pos;
    int32  error;
    float  p_term;
    float  i_term;
    float  d_term;
    float  output;

    current_pos = (int32)Motor2_GetPosition();
    error = target_pos - current_pos;

    p_term = Encoder2_Kp * (float)error;

    E2_Integral += Encoder2_Ki * (float)error;
    if (E2_Integral > POS_PID_I_MAX) {
        E2_Integral = POS_PID_I_MAX;
    }
    if (E2_Integral < -POS_PID_I_MAX) {
        E2_Integral = -POS_PID_I_MAX;
    }
    i_term = E2_Integral;

    d_term = Encoder2_Kd * (float)(current_pos - E2_LastPos);
    E2_LastPos = (int16)current_pos;

    output = p_term + i_term - d_term;
    if (output > POS_PID_OUT_MAX) {
        output = POS_PID_OUT_MAX;
    }
    if (output < POS_PID_OUT_MIN) {
        output = POS_PID_OUT_MIN;
    }

    Motor2_SetSpeed((int16)output);
    return (int16)output;
}
