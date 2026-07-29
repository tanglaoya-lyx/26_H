#ifndef __BALANCE_H__
#define __BALANCE_H__

#include "zf_common_headfile.h"

/* 管道可运动长度，单位 cm */
#define BALL_PIPE_LENGTH_CM        26.5f

/* 两编码器之间距离，单位 cm */
#define ENCODER_DISTANCE_CM        21.0f

/* 重力加速度，单位 cm/s^2 */
#define BALANCE_GRAVITY_CM_S2      981.0f

/* 摩擦力等效加速度，单位 cm/s^2
 * 如果暂时不考虑摩擦，可以设为 0.0f
 * 后续可以根据实验调整，比如 5.0f、10.0f
 */
#define BALANCE_FRICTION_ACC_CM_S2 0.0f

float Balance_CalcB(float distance);

/* 根据左右轮实际位移 cm，计算小车前后方向加速度 cm/s^2 */
float Balance_CalcCarAccel(float left_distance_cm, float right_distance_cm, float dt_s);

/* 根据加速度计算抵消该加速度水管需要转过的角度，返回角度制 */
float Balance_CalcCompensateAngle(float accel_cm_s2);

/*根据水管需要转过的角度值传回步进电机需要转过的角度值*/

#endif
