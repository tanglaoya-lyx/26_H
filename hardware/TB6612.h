/*********************************************************************************************************************
 * TB6612FNG 双路直流电机驱动模块
 *
 * 适用平台          TI MSPM0G3507（天猛星）
 * 开发环境          Keil MDK 5.37+
 * 依赖              逐飞库 zf_driver_pwm / zf_driver_gpio
 *
 * ==================== 接线说明 ====================
 *   TB6612模块     MSPM0G3507     IOMUX编号         说明
 *   PWMA      ---  PA12           IOMUX_PINCM13     TIMG0_C0  PWM信号A
 *   AIN2      ---  PB19           IOMUX_PINCM52     GPIO      A路方向控制2
 *   AIN1      ---  PB17           IOMUX_PINCM50     GPIO      A路方向控制1
 *   BIN1      ---  PA16           IOMUX_PINCM17     GPIO      B路方向控制1
 *   BIN2      ---  PB24           IOMUX_PINCM57     GPIO      B路方向控制2
 *   PWMB      ---  PA13           IOMUX_PINCM14     TIMG0_C1  PWM信号B
 *   A01/A02   ---  接电机M2/M1   (Motor A输出)
 *   B01/B02   ---  接电机M4/M3   (Motor B输出)
 *   VCC       ---  5V/3V3（根据模块电压选择）
 *   GND       ---  GND
 *   VM        ---  电机电源（5V~12V）
 *   STBY      ---  可接GPIO或直接拉高（高电平=正常工作）
 *
 * ==================== 真值表 ====================
 *   AIN1 / BIN1    AIN2 / BIN2    电机状态
 *     0              0            刹车（短路制动）
 *     0              1            反转
 *     1              0            正转
 *     1              1            刹车（短路制动）
 *
 *   PWMA / PWMB: 通过 PWM 占空比调节电机转速（0 ~ PWM_DUTY_MAX）
 *
 * ==================== 使用示例 ====================
 *   #include "TB6612.h"
 *   int main(void)
 *   {
 *       clock_init(SYSTEM_CLOCK_80M);
 *       TB6612_Init();
 *       TB6612_SetMotorA(5000);   // 电机A正转，50%占空比
 *       TB6612_SetMotorB(-3000);  // 电机B反转，30%占空比
 *       while(1) { }
 *   }
 ********************************************************************************************************************/

#ifndef __TB6612_H
#define __TB6612_H

#include "zf_common_headfile.h"

/* ==================== PWM 占空比范围 ==================== */
#define TB6612_DUTY_MAX     (10000u)        /* 与逐飞库 PWM_DUTY_MAX 一致，范围 0 ~ 10000 */

/* ==================== PWM 频率 ==================== */
#define TB6612_PWM_FREQ     (10000u)        /* PWM 频率 10kHz */

/* ==================== 引脚宏定义 ==================== */
#define TB6612_PWMA_PIN     PWM_TIM_G0_CH0_A12      /* PA12, TIMG0_C0, AF4 */
#define TB6612_PWMB_PIN     PWM_TIM_G0_CH1_A13      /* PA13, TIMG0_C1, AF5 */

#define TB6612_AIN1_PIN     B17                     /* PB17, 方向控制A1 */
#define TB6612_AIN2_PIN     B19                     /* PB19, 方向控制A2 */
#define TB6612_BIN1_PIN     A16                     /* PA16, 方向控制B1 */
#define TB6612_BIN2_PIN     B24                     /* PB24, 方向控制B2 */

/* ==================== 对外接口函数 ==================== */
void TB6612_Init(void);                             /* 初始化TB6612：PWM+GPIO */

void TB6612_SetMotorA(int16 speed);                 /* 电机A调速：speed范围 -10000~+10000，正=正转，负=反转 */
void TB6612_SetMotorB(int16 speed);                 /* 电机B调速：speed范围 -10000~+10000 */

void TB6612_StopMotorA(void);                       /* 电机A刹车（短路制动） */
void TB6612_StopMotorB(void);                       /* 电机B刹车（短路制动） */
void TB6612_StopAll(void);                          /* 两路电机同时刹车 */

#endif
