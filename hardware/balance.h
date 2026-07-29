#ifndef __BALANCE_H
#define __BALANCE_H

#include "zf_common_headfile.h"

/**
 * @brief  根据给定面积 distance，计算二次函数 f(x) = -x² + bx 的 b 值
 *
 *         函数与 x 轴围成的面积 = distance
 *         数学关系：b³ / 6 = distance  →  b = ∛(6 × distance)
 *
 * @param  distance  目标面积（与 x 轴围成的区域）
 * @return float     b 值
 */
float Balance_CalcB(float distance);

#endif
