#include "balance.h"
#include <math.h>

/**
 * @brief  根据给定面积 distance，计算二次函数 f(x) = -x² + bx 的 b 值
 * @param  distance  目标面积
 * @return float     b 值
 */
float Balance_CalcB(float distance)
{
    return powf(6.0f * distance, 1.0f / 3.0f);
}

/**
 * @brief  根据左右编码器传回的实际距离，计算小车前进/后退方向加速度
 * @param  left_distance_cm   左轮当前累计距离，单位 cm
 * @param  right_distance_cm  右轮当前累计距离，单位 cm
 * @param  dt_s               调用周期，单位 s
 * @return float              小车前后方向加速度，单位 cm/s^2
 *
 * @note
 * 小车近似在两轮中间，因此小车中心位移：
 * center_distance = (left_distance + right_distance) / 2
 *
 * 仅计算前进/后退方向加速度，不计算转弯带来的横向加速度。
 */
float Balance_CalcCarAccel(float left_distance_cm, float right_distance_cm, float dt_s)
{
    static float last_center_distance_cm = 0.0f;
    static float last_speed_cm_s = 0.0f;
    static uint8_t first_call = 1;

    float center_distance_cm;
    float speed_cm_s;
    float accel_cm_s2;

    if (dt_s <= 0.0f)
    {
        return 0.0f;
    }

    center_distance_cm = (left_distance_cm + right_distance_cm) * 0.5f;

    if (first_call)
    {
        first_call = 0;
        last_center_distance_cm = center_distance_cm;
        last_speed_cm_s = 0.0f;
        return 0.0f;
    }

    speed_cm_s = (center_distance_cm - last_center_distance_cm) / dt_s;
    accel_cm_s2 = (speed_cm_s - last_speed_cm_s) / dt_s;

    last_center_distance_cm = center_distance_cm;
    last_speed_cm_s = speed_cm_s;

    return accel_cm_s2;
}

/**
 * @brief  根据小车加速度，计算抵消该加速度需要转过的角度
 * @param  accel_cm_s2  小车前后方向加速度，单位 cm/s^2
 * @return float        需要转过的角度，单位 degree
 *
 * @note
 * 当小车加速时，小球在车体坐标系中会受到反向惯性作用。
 * 通过让管道产生倾角，使重力沿管道方向的分量抵消该变化。
 *
 * 简化公式：
 * g * sin(theta) = a + friction
 *
 * theta = asin((a + friction) / g)
 */
float Balance_CalcCompensateAngle(float accel_cm_s2)
{
    float target_accel;
    float sin_value;
    float angle_rad;
    float angle_deg;

    target_accel = accel_cm_s2;

    /* 加上摩擦补偿，方向与加速度方向一致 */
    if (target_accel > 0.0f)
    {
        target_accel += BALANCE_FRICTION_ACC_CM_S2;
    }
    else if (target_accel < 0.0f)
    {
        target_accel -= BALANCE_FRICTION_ACC_CM_S2;
    }

    sin_value = target_accel / BALANCE_GRAVITY_CM_S2;

    /* 防止 asin 输入超过 [-1, 1] */
    if (sin_value > 1.0f)
    {
        sin_value = 1.0f;
    }
    else if (sin_value < -1.0f)
    {
        sin_value = -1.0f;
    }

    angle_rad = asinf(sin_value);
    angle_deg = angle_rad * 57.2957795f;

    return angle_deg;
}
