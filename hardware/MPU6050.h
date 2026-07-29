
/*********************************************************************************************************************
 * MPU6050 六轴传感器驱动（软件I2C版 - TI driverlib 位操作实现）
 *
 * 适用平台          TI MSPM0G3507（天猛星）
 * 开发环境          Keil MDK 5.37+
 * 依赖              TI MSPM0 SDK driverlib（工程中已包含即可，不依赖SysConfig、不依赖逐飞库）
 *
 * ==================== 接线说明 ====================
 *   MPU6050模块(GY-521)     MSPM0G3507
 *   VCC          ---------  3V3
 *   GND          ---------  GND
 *   SCL          ---------  PA1
 *   SDA          ---------  PA0
 *   AD0          ---------  GND（悬空/接地 = 器件地址0x68，接VCC = 0x69）
 *
 * 注意：PA0/PA1 是开漏(ODIO)引脚，必须依赖 GY-521 模块板载上拉电阻（模块自带，直接接线即可）
 *       若用洛达/裸片MPU6050无上拉，需在SCL/SDA上外接4.7kΩ上拉到3V3
 *
 * ==================== Keil 添加步骤 ====================
 * 1. 将 MPU6050.c / MPU6050.h 复制到工程目录（如 hardware 文件夹）
 * 2. Project 窗口右键分组 -> Add Existing Files -> 添加 MPU6050.c
 * 3. 魔术棒 -> C/C++ -> Include Paths 中添加 MPU6050.h 所在路径
 *
 * ==================== 使用示例 ====================
 *   #include "MPU6050.h"
 *   MPU6050_Data_t     d;                        // 原始数据
 *   MPU6050_Attitude_t att = {0};                // 姿态角（初始化为0）
 *
 *   int main(void)
 *   {
 *       // ...先完成系统时钟初始化(SYSCFG_DL_init或clock_init等)...
 *       while (MPU6050_Init())    { }            // 初始化，失败则检查接线
 *       MPU6050_CalibrateGyro(200);              // 校准零偏，期间保持模块静止(约0.5s)
 *       while (1)
 *       {
 *           MPU6050_GetData(&d);                 // 读取原始数据(可选)
 *           MPU6050_UpdateAttitude(&att, 0.005f);// 姿态解算，严格按5ms周期调用
 *           // att.Pitch 俯仰角  att.Roll 横滚角  att.Yaw 偏航角(会漂移)
 *           // ...延时5ms(需与上面dt一致)...
 *       }
 *   }
 ********************************************************************************************************************/

#ifndef __MPU6050_H
#define __MPU6050_H

#include <stdint.h>

/* ==================== MPU6050 器件地址 ==================== */
#define MPU6050_ADDRESS         0x68        /* 7位器件地址，AD0接地=0x68，AD0接VCC=0x69 */

/* ==================== MPU6050 寄存器地址表 ==================== */
#define MPU6050_SMPLRT_DIV      0x19        /* 采样率分频寄存器：采样率=1kHz/(1+分频值) */
#define MPU6050_CONFIG          0x1A        /* 配置寄存器：数字低通滤波器DLPF */
#define MPU6050_GYRO_CONFIG     0x1B        /* 陀螺仪配置寄存器：量程设置 */
#define MPU6050_ACCEL_CONFIG    0x1C        /* 加速度计配置寄存器：量程设置 */
#define MPU6050_INT_PIN_CFG     0x37        /* 中断/旁路配置寄存器 */
#define MPU6050_INT_ENABLE      0x38        /* 中断使能寄存器 */
#define MPU6050_ACCEL_XOUT_H    0x3B        /* 加速度X轴高8位（连续14字节：加速度+温度+陀螺仪） */
#define MPU6050_TEMP_OUT_H      0x41        /* 温度高8位 */
#define MPU6050_GYRO_XOUT_H     0x43        /* 陀螺仪X轴高8位 */
#define MPU6050_USER_CTRL       0x6A        /* 用户控制寄存器 */
#define MPU6050_PWR_MGMT_1      0x6B        /* 电源管理寄存器1：复位/睡眠/时钟源 */
#define MPU6050_PWR_MGMT_2      0x6C        /* 电源管理寄存器2：各轴独立待机 */
#define MPU6050_WHO_AM_I        0x75        /* 器件ID寄存器，固定读出0x68 */

/* ==================== 灵敏度换算系数 ====================
 * 与 MPU6050.c 中 Init 的量程配置对应，若修改量程需同步修改：
 *   陀螺仪 ±250dps→131.0  ±500dps→65.5  ±1000dps→32.8  ±2000dps→16.4
 *   加速度 ±2g→16384      ±4g→8192      ±8g→4096       ±16g→2048   */
#define MPU6050_GYRO_SENS       16.4f       /* 陀螺仪灵敏度 LSB/(°/s)，对应±2000dps */
#define MPU6050_ACCEL_SENS      4096.0f     /* 加速度计灵敏度 LSB/g，对应±8g */

/* ==================== 数据结构 ==================== */
typedef struct
{
    int16_t AccX;                           /* 加速度X轴原始值，除以MPU6050_ACCEL_SENS得单位g */
    int16_t AccY;                           /* 加速度Y轴原始值 */
    int16_t AccZ;                           /* 加速度Z轴原始值 */
    int16_t Temp;                           /* 温度原始值，换算：温度=Temp/340+36.53 (℃) */
    int16_t GyroX;                          /* 角速度X轴原始值，除以MPU6050_GYRO_SENS得单位°/s */
    int16_t GyroY;                          /* 角速度Y轴原始值 */
    int16_t GyroZ;                          /* 角速度Z轴原始值 */
} MPU6050_Data_t;

typedef struct
{
    float Pitch;                            /* 俯仰角(°)，绕Y轴，抬头为正 */
    float Roll;                             /* 横滚角(°)，绕X轴，右倾为正 */
    float Yaw;                              /* 偏航角(°)，绕Z轴，纯陀螺积分，长时间会漂移 */
} MPU6050_Attitude_t;

/* ==================== 对外接口函数 ==================== */
uint8_t MPU6050_Init(void);                                             /* 初始化，返回0成功 1失败 */
uint8_t MPU6050_GetID(void);                                            /* 读器件ID，正常返回0x68 */
void    MPU6050_GetData(MPU6050_Data_t *data);                          /* 突发读取全部原始数据 */
void    MPU6050_GetAccel(int16_t *ax, int16_t *ay, int16_t *az);        /* 仅读三轴加速度 */
void    MPU6050_GetGyro(int16_t *gx, int16_t *gy, int16_t *gz);         /* 仅读三轴角速度 */
float   MPU6050_GetTemp(void);                                          /* 读芯片温度，单位℃ */
void    MPU6050_CalibrateGyro(uint16_t sample_num);                     /* 陀螺仪零偏校准，需保持静止 */
void    MPU6050_UpdateAttitude(MPU6050_Attitude_t *att, float dt);      /* 互补滤波姿态解算，dt=调用周期(秒) */

/* ==================== 底层寄存器读写（供扩展使用） ==================== */
void    MPU6050_WriteReg(uint8_t reg, uint8_t data);                    /* 写单个寄存器 */
uint8_t MPU6050_ReadReg(uint8_t reg);                                   /* 读单个寄存器 */
void    MPU6050_ReadRegs(uint8_t reg, uint8_t *buf, uint8_t len);       /* 连续读多个寄存器 */

#endif
