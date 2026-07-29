/*********************************************************************************************************************
 * ICM42688 六轴 IMU 驱动（软件 SPI 版 — 逐飞库 GPIO 位操作实现）
 *
 * 适用平台          TI MSPM0G3507（天猛星）
 * 开发环境          Keil MDK 5.37+
 * 依赖              逐飞库（zf_common_headfile.h / zf_driver_gpio）
 *
 * ==================== 接线说明 ====================
 *   ICM42688模块              MSPM0G3507
 *   VCC            ---------  3V3
 *   GND            ---------  GND
 *   SCLK           ---------  PB16  (SPI 时钟)
 *   MOSI(SDI)      ---------  PB15  (主机输出→从机输入)
 *   MISO(SDO)      ---------  PB7   (从机输出→主机输入)
 *   CS             ---------  PB26  (片选，低有效)
 *   INT            ---------  (可选) GPIO 中断引脚
 *
 * SPI 模式：Mode 0 (CPOL=0, CPHA=0)，MSB first，软件模拟 ≤2MHz
 *
 * ==================== 使用示例 ====================
 *   #include "ICM42688.h"
 *   ICM42688_Data_t     d;                        // 原始数据
 *   ICM42688_Attitude_t att = {0};                // 姿态角（初始化为0）
 *
 *   int main(void)
 *   {
 *       // ...先完成系统时钟初始化(clock_init等)...
 *       while (ICM42688_Init())    { }            // 初始化，失败则检查接线
 *       ICM42688_CalibrateGyro(200);              // 校准零偏，期间保持模块静止(约0.5s)
 *       while (1)
 *       {
 *           ICM42688_GetData(&d);                 // 读取原始数据(可选)
 *           ICM42688_UpdateAttitude(&att, 0.005f);// 姿态解算，严格按5ms周期调用
 *           // att.Pitch 俯仰角  att.Roll 横滚角  att.Yaw 偏航角(会漂移)
 *           // ...延时5ms(需与上面dt一致)...
 *       }
 *   }
 ********************************************************************************************************************/

#ifndef __ICM42688_H
#define __ICM42688_H

#include <stdint.h>

/* ==================== ICM42688 寄存器地址表（Bank 0） ==================== */
#define ICM42688_DEVICE_CONFIG      0x11        /* 器件配置：软复位控制 */
#define ICM42688_DRIVE_CONFIG       0x13        /* 驱动配置 */
#define ICM42688_INT_CONFIG         0x14        /* 中断配置 */
#define ICM42688_FIFO_CONFIG        0x16        /* FIFO 配置 */
#define ICM42688_TEMP_DATA1         0x1D        /* 温度高8位 */
#define ICM42688_TEMP_DATA0         0x1E        /* 温度低8位 */
#define ICM42688_ACCEL_DATA_X1      0x1F        /* 加速度X高8位（连续12字节：三轴加速度+三轴角速度） */
#define ICM42688_GYRO_DATA_X1       0x25        /* 角速度X高8位 */
#define ICM42688_INT_STATUS         0x2D        /* 中断状态 */
#define ICM42688_FIFO_COUNTH        0x2E        /* FIFO 计数高8位 */
#define ICM42688_FIFO_COUNTL        0x2F        /* FIFO 计数低8位 */
#define ICM42688_FIFO_DATA          0x30        /* FIFO 数据读取端口 */
#define ICM42688_SIGNAL_PATH_RESET  0x4B        /* 信号通路复位 */
#define ICM42688_INTF_CONFIG0       0x4C        /* 接口配置0（SPI/CLK极性等） */
#define ICM42688_INTF_CONFIG1       0x4D        /* 接口配置1 */
#define ICM42688_PWR_MGMT0          0x4E        /* 电源管理：模式控制（Gyro/Accel LN/LP） */
#define ICM42688_GYRO_CONFIG0       0x4F        /* 陀螺仪配置0：ODR + 量程 */
#define ICM42688_ACCEL_CONFIG0      0x50        /* 加速度计配置0：ODR + 量程 */
#define ICM42688_GYRO_CONFIG1       0x51        /* 陀螺仪配置1：温度补偿滤波器 */
#define ICM42688_ACCEL_CONFIG1      0x53        /* 加速度计配置1 */
#define ICM42688_INT_CONFIG0        0x63        /* 中断配置0 */
#define ICM42688_INT_CONFIG1        0x64        /* 中断配置1 */
#define ICM42688_INT_SOURCE0        0x65        /* 中断源0 */
#define ICM42688_WHO_AM_I           0x75        /* 器件ID寄存器，固定读出 0x47 */
#define ICM42688_REG_BANK_SEL       0x76        /* Bank 选择寄存器（所有 Bank 通用） */

/* ==================== 寄存器位定义 ==================== */
/* -- DEVICE_CONFIG -- */
#define ICM42688_SOFT_RESET         0x01        /* 写1触发软复位，硬件自动清零 */

/* -- PWR_MGMT0 -- */
#define ICM42688_GYRO_MODE_LN       0x0C        /* Gyro Low Noise 模式，bit[3:2]=11 */
#define ICM42688_ACCEL_MODE_LN      0x03        /* Accel Low Noise 模式，bit[1:0]=11 */
#define ICM42688_PWR_MGMT0_LN       (ICM42688_GYRO_MODE_LN | ICM42688_ACCEL_MODE_LN)

/* -- GYRO_CONFIG0 -- */
#define ICM42688_GYRO_ODR_1KHZ      0x00        /* 1kHz ODR (bit[7:5]=000) */
#define ICM42688_GYRO_FS_2000       0x00        /* ±2000dps (bit[4:0]=00000) */
#define ICM42688_GYRO_CONFIG0_VAL   (ICM42688_GYRO_ODR_1KHZ | ICM42688_GYRO_FS_2000)

/* -- ACCEL_CONFIG0 -- */
#define ICM42688_ACCEL_ODR_1KHZ     0x00        /* 1kHz ODR (bit[7:5]=000) */
#define ICM42688_ACCEL_FS_16G       0x00        /* ±16g (bit[4:0]=00000) */
#define ICM42688_ACCEL_CONFIG0_VAL  (ICM42688_ACCEL_ODR_1KHZ | ICM42688_ACCEL_FS_16G)

/* ==================== 灵敏度换算系数 ==================== */
#define ICM42688_GYRO_SENS          16.4f       /* 陀螺仪灵敏度 LSB/(°/s)，±2000dps */
#define ICM42688_ACCEL_SENS         2048.0f     /* 加速度计灵敏度 LSB/g，±16g */
#define ICM42688_TEMP_SENS          132.48f     /* 温度灵敏度 LSB/℃ */
#define ICM42688_TEMP_OFFSET        25.0f       /* 温度偏移 ℃ */

/* ==================== 数据结构 ==================== */
typedef struct
{
    int16_t AccX;                               /* 加速度X轴原始值，除以ICM42688_ACCEL_SENS得单位g */
    int16_t AccY;                               /* 加速度Y轴原始值 */
    int16_t AccZ;                               /* 加速度Z轴原始值 */
    int16_t GyroX;                              /* 角速度X轴原始值，除以ICM42688_GYRO_SENS得单位°/s */
    int16_t GyroY;                              /* 角速度Y轴原始值 */
    int16_t GyroZ;                              /* 角速度Z轴原始值 */
    int16_t Temp;                               /* 温度原始值，换算：(float)Temp/ICM42688_TEMP_SENS+ICM42688_TEMP_OFFSET */
} ICM42688_Data_t;

typedef struct
{
    float Pitch;                                /* 俯仰角(°)，绕Y轴，抬头为正 */
    float Roll;                                 /* 横滚角(°)，绕X轴，右倾为正 */
    float Yaw;                                  /* 偏航角(°)，绕Z轴，纯陀螺积分，长时间会漂移 */
} ICM42688_Attitude_t;

/* ==================== 对外接口函数 ==================== */
uint8_t ICM42688_Init(void);                                                /* 初始化，返回0成功 1失败 */
uint8_t ICM42688_GetID(void);                                               /* 读器件ID，正常返回0x47 */
void    ICM42688_GetData(ICM42688_Data_t *data);                             /* 突发读取全部原始数据（12字节） */
void    ICM42688_GetAccel(int16_t *ax, int16_t *ay, int16_t *az);           /* 仅读三轴加速度 */
void    ICM42688_GetGyro(int16_t *gx, int16_t *gy, int16_t *gz);            /* 仅读三轴角速度 */
float   ICM42688_GetTemp(void);                                              /* 读芯片温度，单位℃ */
void    ICM42688_CalibrateGyro(uint16_t sample_num);                        /* 陀螺仪零偏校准，需保持静止 */
void    ICM42688_UpdateAttitude(ICM42688_Attitude_t *att, float dt);        /* 互补滤波姿态解算，dt=调用周期(秒) */

/* ==================== 底层寄存器读写（供扩展使用） ==================== */
void    ICM42688_SelectBank(uint8_t bank);                                   /* 切换 Bank（仅 Bank0 有定义，扩展预留） */
void    ICM42688_WriteReg(uint8_t reg, uint8_t data);                       /* 写单个寄存器 */
uint8_t ICM42688_ReadReg(uint8_t reg);                                      /* 读单个寄存器 */
void    ICM42688_ReadRegs(uint8_t reg, uint8_t *buf, uint8_t len);          /* 连续读多个寄存器 */

#endif
