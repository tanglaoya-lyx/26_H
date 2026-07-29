/*********************************************************************************************************************
 * 8路红外循迹模块驱动（仿 STM32 查表法版本）
 *
 * 适用平台          TI MSPM0G3507（天猛星）
 * 开发环境          Keil MDK 5.37+
 * 依赖              TI MSPM0 SDK driverlib
 *
 * ==================== 接线说明 ====================
 *   模块传感器     MSPM0G3507     IOMUX编号
 *   X1(最左)  ---  PB25           IOMUX_PINCM58
 *   X2        ---  PA18           IOMUX_PINCM19
 *   X3        ---  PB21           IOMUX_PINCM54
 *   X4        ---  PB22           IOMUX_PINCM55
 *   X5        ---  PA30           IOMUX_PINCM31
 *   X6        ---  PB0            IOMUX_PINCM33
 *   X7        ---  PB1            IOMUX_PINCM34
 *   X8(最右)  ---  PB10           IOMUX_PINCM43
 *   VCC       ---  3V3
 *   GND       ---  GND
 ********************************************************************************************************************/

#ifndef __IR_TRACKING_H
#define __IR_TRACKING_H
#include "zf_common_headfile.h"

#include <ti/devices/msp/msp.h>
#include <ti/driverlib/driverlib.h>

/* ==================== 传感器读取宏 ====================
 * 用法同 STM32 版：expired(x1==0) 表示 X1 检测到黑线（低有效）
 * 若模块为高有效，将宏中的 ==0 改为 !=0 即可 */
#define x1   DL_GPIO_readPins(GPIOB, DL_GPIO_PIN_25)   /* PB25 */
#define x2   DL_GPIO_readPins(GPIOA, DL_GPIO_PIN_18)   /* PA18 */
#define x3   DL_GPIO_readPins(GPIOB, DL_GPIO_PIN_21)   /* PB21 */
#define x4   DL_GPIO_readPins(GPIOB, DL_GPIO_PIN_22)   /* PB22 */
#define x5   DL_GPIO_readPins(GPIOA, DL_GPIO_PIN_30)   /* PA30 */
#define x6   DL_GPIO_readPins(GPIOB, DL_GPIO_PIN_0)    /* PB0  */
#define x7   DL_GPIO_readPins(GPIOB, DL_GPIO_PIN_1)    /* PB1  */
#define x8   DL_GPIO_readPins(GPIOB, DL_GPIO_PIN_10)   /* PB10 */


/* ==================== PID 控制变量（供 Move 模块使用） ==================== */
extern int   error;              /* 当前偏差 */
extern int   last_error;         /* 上一次偏差（微分项用） */
extern float Kp;                 /* 比例系数 */
extern float Kd;                 /* 微分系数 */
extern int   base_speed;         /* 基础速度 */
extern int   left_speed;         /* 左轮速度 */
extern int   right_speed;        /* 右轮速度 */
extern int   out;                /* PID 输出 */

/* ==================== 对外接口函数 ==================== */
void Irtracking_Init(void);      /* 初始化8路GPIO为浮空输入 */
int  Track_GetError(void);       /* 查表获取偏差值，范围 -7 ~ +7 */

#endif
