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
