/*********************************************************************************************************************
 * 速度环 PID（PI 算法，含积分限幅抗饱和）
 *
 * 适用平台          TI MSPM0G3507（天猛星）
 * 依赖              Motor.h（电机驱动+编码器读取）
 *
 * 说明：
 *   - 左轮 = Motor1，右轮 = Motor2，两路 PID 独立可调
 *   - 输入 target_speed：目标速度，单位 = 编码器脉冲增量/控制周期
 *   - 反馈 actual_speed：MotorX_GetSpeed() 返回的编码器增量
 *   - 输出：PWM 占空比 -10000 ~ +10000，直接写入电机
 *   - 应在定时中断中周期调用（如 5ms），需要用户把调用放在 isr 回调中
 *
 * 编码器参数：
 *   MG513X 电机，13线编码器，减速比 1:28
 *   Motor2(硬件 QEI)：52 脉冲/电机转，输出轴 1 转 = 52 × 28 = 1456 脉冲
 *   Motor1(软件 2×)：26 脉冲/电机转，输出轴 1 转 = 26 × 28 = 728 脉冲
 *
 * 调参建议：
 *   1. 先设 Ki = Kd = 0，逐步加大 Kp 直到电机振荡
 *   2. Kp 取振荡值的 60%，然后逐步加 Ki 消除静差
 *   3. 如震动过大，可加微量 Kd（一般速度环不用）
 ********************************************************************************************************************/

#include "Motor_PID.h"
#include "Motor.h"

/* ==================== PID 参数定义（初始值，运行时可在 main 中修改） ==================== */
float Motor1_Kp = 200.0f;   /* 比例：error=10 时 P=2000 ≈ 20% PWM */
float Motor1_Ki = 5.0f;     /* 积分：消除稳态静差（纯P有误差时补上） */
float Motor1_Kd = 0.0f;     /* 微分：速度环一般不用 */

float Motor2_Kp = 200.0f;
float Motor2_Ki = 5.0f;
float Motor2_Kd = 0.0f;

/* ==================== 供外部读取的实际速度（脉冲增量/周期） ==================== */
int16 Motor1_ActualSpeed = 0;
int16 Motor2_ActualSpeed = 0;

/* ==================== PID 内部状态（静态变量，不暴露） ==================== */
static float  M1_Integral    = 0.0f;   /* Motor1 积分累加 */
static int16  M1_LastSpeed   = 0;      /* Motor1 上次实际速度（微分用） */
static int16  M1_LastOutput  = 0;      /* Motor1 上次输出（条件积分门控用） */

static float  M2_Integral    = 0.0f;   /* Motor2 积分累加 */
static int16  M2_LastSpeed   = 0;      /* Motor2 上次实际速度（微分用） */
static int16  M2_LastOutput  = 0;      /* Motor2 上次输出（条件积分门控用） */

/* ============================================================================
 * Motor1 速度环 PID
 * 输入：target_speed — 目标速度（编码器脉冲增量/周期）
 * 返回：实际输出的 PWM 值
 * ============================================================================ */
void Motor1_SpeedPID_Init(void)
{
    M1_Integral  = 0.0f;
    M1_LastSpeed = 0;
}

int16 Motor1_SpeedPID(int16 target_speed)
{
    int16  actual_speed;    /* 当前速度反馈 */
    int16  error;           /* 速度偏差 */
    float  p_term;          /* 比例项 */
    float  i_term;          /* 积分项 */
    float  d_term;          /* 微分项 */
    float  output = 0.0f;     /* PID 输出 */

    /* ---- 1. 读取当前速度（编码器增量） ---- */
    actual_speed = Motor1_GetSpeed();
    Motor1_ActualSpeed = actual_speed;  /* 暴露给外部读取 */

    /* ---- 2. 计算偏差 ---- */
    error = target_speed - actual_speed;

    /* ---- 3. 比例项 ---- */
    p_term = Motor1_Kp * (float)error;

    /* ---- 4. 积分项（条件积分：上周期未饱和才累加，防 windup）---- */
    if (M1_LastOutput < SPEED_PID_OUT_MAX && M1_LastOutput > SPEED_PID_OUT_MIN)
    {
        M1_Integral += Motor1_Ki * (float)error;
    }
    /* 误差过大时不积分（电机还没跟上，积分只会添乱） */
    if (error > 100 || error < -100) {
        M1_Integral = 0.0f;
    }
    if (M1_Integral > SPEED_PID_I_MAX) {
        M1_Integral = SPEED_PID_I_MAX;
    }
    if (M1_Integral < -SPEED_PID_I_MAX) {
        M1_Integral = -SPEED_PID_I_MAX;
    }
    i_term = M1_Integral;

    /* ---- 5. 微分项（基于测量值微分，避免微分冲击）---- */
    d_term = Motor1_Kd * (float)(M1_LastSpeed - actual_speed);
    M1_LastSpeed = actual_speed;

    /* ---- 6. 合成输出并限幅 ---- */
    output = p_term + i_term + d_term;
    if (output > SPEED_PID_OUT_MAX) {
        output = SPEED_PID_OUT_MAX;
    }
    if (output < SPEED_PID_OUT_MIN) {
        output = SPEED_PID_OUT_MIN;
    }

    /* ---- 7. 写入电机 ---- */
    Motor1_SetSpeed((int16)output);
    M1_LastOutput = (int16)output;
    return (int16)output;
}

/* ============================================================================
 * Motor2 速度环 PID（与 Motor1 完全对称）
 * ============================================================================ */
void Motor2_SpeedPID_Init(void)
{
    M2_Integral  = 0.0f;
    M2_LastSpeed = 0;
}

int16 Motor2_SpeedPID(int16 target_speed)
{
    int16  actual_speed;
    int16  error;
    float  p_term;
    float  i_term;
    float  d_term;
    float  output = 0.0f;

    actual_speed = Motor2_GetSpeed();
    Motor2_ActualSpeed = actual_speed;  /* 暴露给外部读取 */
    error = target_speed - actual_speed;

    p_term = Motor2_Kp * (float)error;

    /* 条件积分：上周期未饱和 + 误差不大时才累加 */
    if (M2_LastOutput < SPEED_PID_OUT_MAX && M2_LastOutput > SPEED_PID_OUT_MIN)
    {
        M2_Integral += Motor2_Ki * (float)error;
    }
    if (error > 100 || error < -100) {
        M2_Integral = 0.0f;
    }
    if (M2_Integral > SPEED_PID_I_MAX) {
        M2_Integral = SPEED_PID_I_MAX;
    }
    if (M2_Integral < -SPEED_PID_I_MAX) {
        M2_Integral = -SPEED_PID_I_MAX;
    }
    i_term = M2_Integral;

    d_term = Motor2_Kd * (float)(M2_LastSpeed - actual_speed);
    M2_LastSpeed = actual_speed;

    output = p_term + i_term + d_term;
    if (output > SPEED_PID_OUT_MAX) {
        output = SPEED_PID_OUT_MAX;
    }
    if (output < SPEED_PID_OUT_MIN) {
        output = SPEED_PID_OUT_MIN;
    }

    Motor2_SetSpeed((int16)output);
    M2_LastOutput = (int16)output;
    return (int16)output;
}
