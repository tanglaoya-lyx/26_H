/*********************************************************************************************************************
 * MPU6050 六轴传感器驱动（软件I2C版 - TI driverlib 位操作实现）
 *
 * 实现方式：GPIO模拟I2C时序（位操作），风格与常见OLED软件I2C驱动一致
 * 引脚配置：SCL=PA1  SDA=PA0（可在下方宏定义中修改为任意GPIO）
 * 详细接线、Keil添加步骤、使用示例见 MPU6050.h 文件头注释
 ********************************************************************************************************************/

#include <ti/devices/msp/msp.h>                     /* TI 器件头文件 */
#include <ti/driverlib/driverlib.h>                 /* TI driverlib 库 */
#include <math.h>                                   /* atan2f/sqrtf 姿态解算用 */
#include "MPU6050.h"

/* ==================== 引脚配置（按需修改） ====================
 * SCL -> PA1 (IOMUX_PINCM2)
 * SDA -> PA0 (IOMUX_PINCM1)
 * 注意：换引脚时 PINCM 编号要与引脚对应，见数据手册引脚复用表 */
#define MPU6050_SCL_PINCM       IOMUX_PINCM2        /* SCL引脚的IOMUX编号 */
#define MPU6050_SDA_PINCM       IOMUX_PINCM1        /* SDA引脚的IOMUX编号 */
#define MPU6050_GPIO_PORT       GPIOA               /* 引脚所在GPIO端口 */
#define MPU6050_SCL_PIN         DL_GPIO_PIN_1       /* SCL引脚位掩码 */
#define MPU6050_SDA_PIN         DL_GPIO_PIN_0       /* SDA引脚位掩码 */

/* ==================== 时序参数（按需修改） ==================== */
#define MPU6050_CPU_MHZ         80u                 /* CPU主频(MHz)：逐飞模板80，TI默认空工程32 */
#define MPU6050_I2C_DELAY()     delay_cycles(200)   /* I2C半周期延时：80MHz下约2.5us，约200kHz速率 */

/* 毫秒级延时：仅初始化和校准时使用，不依赖任何外部延时函数 */
#define MPU6050_DELAY_MS(ms)    delay_cycles((uint32_t)(ms) * MPU6050_CPU_MHZ * 1000u)

/* ==================== SCL/SDA 电平操作宏 ==================== */
#define MPU6050_W_SCL(x)        ((x) ? DL_GPIO_setPins(MPU6050_GPIO_PORT, MPU6050_SCL_PIN)   \
                                     : DL_GPIO_clearPins(MPU6050_GPIO_PORT, MPU6050_SCL_PIN))
#define MPU6050_W_SDA(x)        ((x) ? DL_GPIO_setPins(MPU6050_GPIO_PORT, MPU6050_SDA_PIN)   \
                                     : DL_GPIO_clearPins(MPU6050_GPIO_PORT, MPU6050_SDA_PIN))
#define MPU6050_R_SDA()         ((DL_GPIO_readPins(MPU6050_GPIO_PORT, MPU6050_SDA_PIN)) ? 1 : 0)

/* 陀螺仪零偏校准值（由 MPU6050_CalibrateGyro 计算，解算时自动扣除） */
static float s_gyro_offset[3] = {0.0f, 0.0f, 0.0f};

/*********************************************************************************************************************
 * 内部函数：SDA切换为输出模式（主机发送数据时）
 ********************************************************************************************************************/
static void MPU6050_SDA_OutMode(void)
{
    DL_GPIO_initDigitalOutput(MPU6050_SDA_PINCM);                       /* IOMUX配置为GPIO输出 */
    DL_GPIO_enableOutput(MPU6050_GPIO_PORT, MPU6050_SDA_PIN);           /* 使能输出驱动 */
}

/*********************************************************************************************************************
 * 内部函数：SDA切换为输入模式（主机读数据/等ACK时释放总线）
 ********************************************************************************************************************/
static void MPU6050_SDA_InMode(void)
{
    DL_GPIO_disableOutput(MPU6050_GPIO_PORT, MPU6050_SDA_PIN);          /* 关闭输出驱动，释放总线 */
    DL_GPIO_initDigitalInput(MPU6050_SDA_PINCM);                        /* IOMUX配置为GPIO输入 */
}

/*********************************************************************************************************************
 * 内部函数：I2C起始信号（SCL高电平期间，SDA由高变低）
 ********************************************************************************************************************/
static void MPU6050_I2C_Start(void)
{
    MPU6050_SDA_OutMode();
    MPU6050_W_SDA(1);                                                   /* SDA先拉高 */
    MPU6050_W_SCL(1);                                                   /* SCL拉高 */
    MPU6050_I2C_DELAY();
    MPU6050_W_SDA(0);                                                   /* SCL高期间SDA下拉 = 起始 */
    MPU6050_I2C_DELAY();
    MPU6050_W_SCL(0);                                                   /* 钳住总线准备传数据 */
    MPU6050_I2C_DELAY();
}

/*********************************************************************************************************************
 * 内部函数：I2C停止信号（SCL高电平期间，SDA由低变高）
 ********************************************************************************************************************/
static void MPU6050_I2C_Stop(void)
{
    MPU6050_SDA_OutMode();
    MPU6050_W_SDA(0);                                                   /* SDA先拉低 */
    MPU6050_I2C_DELAY();
    MPU6050_W_SCL(1);                                                   /* SCL拉高 */
    MPU6050_I2C_DELAY();
    MPU6050_W_SDA(1);                                                   /* SCL高期间SDA上拉 = 停止 */
    MPU6050_I2C_DELAY();
}

/*********************************************************************************************************************
 * 内部函数：发送一个字节（高位在前）
 ********************************************************************************************************************/
static void MPU6050_I2C_SendByte(uint8_t byte)
{
    uint8_t i;
    MPU6050_SDA_OutMode();
    for (i = 0; i < 8; i++)
    {
        MPU6050_W_SDA((byte & 0x80) ? 1 : 0);                           /* 先放最高位到SDA */
        byte <<= 1;
        MPU6050_I2C_DELAY();
        MPU6050_W_SCL(1);                                               /* SCL高，从机采样 */
        MPU6050_I2C_DELAY();
        MPU6050_W_SCL(0);                                               /* SCL低，准备下一位 */
        MPU6050_I2C_DELAY();
    }
}

/*********************************************************************************************************************
 * 内部函数：接收一个字节（高位在前）
 ********************************************************************************************************************/
static uint8_t MPU6050_I2C_RecvByte(void)
{
    uint8_t i, byte = 0;
    MPU6050_SDA_InMode();                                               /* 释放SDA，由从机驱动 */
    for (i = 0; i < 8; i++)
    {
        MPU6050_W_SCL(1);                                               /* SCL高，数据有效 */
        MPU6050_I2C_DELAY();
        byte <<= 1;
        if (MPU6050_R_SDA())                                            /* 读取SDA电平 */
        {
            byte |= 0x01;
        }
        MPU6050_W_SCL(0);
        MPU6050_I2C_DELAY();
    }
    return byte;
}

/*********************************************************************************************************************
 * 内部函数：等待从机应答
 * 返回值：0=收到ACK  1=收到NACK（从机无应答，检查接线/地址）
 ********************************************************************************************************************/
static uint8_t MPU6050_I2C_WaitAck(void)
{
    uint8_t ack;
    MPU6050_SDA_InMode();                                               /* 释放SDA，由从机拉低应答 */
    MPU6050_I2C_DELAY();
    MPU6050_W_SCL(1);                                                   /* 第9个时钟 */
    MPU6050_I2C_DELAY();
    ack = MPU6050_R_SDA();                                              /* SDA为0表示从机应答 */
    MPU6050_W_SCL(0);
    MPU6050_I2C_DELAY();
    return ack;
}

/*********************************************************************************************************************
 * 内部函数：主机发送应答
 * 参数：ack  0=ACK(继续读)  1=NACK(结束读)
 ********************************************************************************************************************/
static void MPU6050_I2C_SendAck(uint8_t ack)
{
    MPU6050_SDA_OutMode();
    MPU6050_W_SDA(ack);
    MPU6050_I2C_DELAY();
    MPU6050_W_SCL(1);                                                   /* 第9个时钟 */
    MPU6050_I2C_DELAY();
    MPU6050_W_SCL(0);
    MPU6050_I2C_DELAY();
}

/*********************************************************************************************************************
 * 函 数 名：MPU6050_WriteReg
 * 功    能：写单个寄存器
 * 参    数：reg=寄存器地址  data=写入的值
 ********************************************************************************************************************/
void MPU6050_WriteReg(uint8_t reg, uint8_t data)
{
    MPU6050_I2C_Start();
    MPU6050_I2C_SendByte((MPU6050_ADDRESS << 1) | 0);                   /* 器件地址+写位 */
    MPU6050_I2C_WaitAck();
    MPU6050_I2C_SendByte(reg);                                          /* 寄存器地址 */
    MPU6050_I2C_WaitAck();
    MPU6050_I2C_SendByte(data);                                         /* 数据 */
    MPU6050_I2C_WaitAck();
    MPU6050_I2C_Stop();
}

/*********************************************************************************************************************
 * 函 数 名：MPU6050_ReadReg
 * 功    能：读单个寄存器
 * 参    数：reg=寄存器地址
 * 返 回 值：寄存器的值
 ********************************************************************************************************************/
uint8_t MPU6050_ReadReg(uint8_t reg)
{
    uint8_t data;
    MPU6050_I2C_Start();
    MPU6050_I2C_SendByte((MPU6050_ADDRESS << 1) | 0);                   /* 先写寄存器地址 */
    MPU6050_I2C_WaitAck();
    MPU6050_I2C_SendByte(reg);
    MPU6050_I2C_WaitAck();
    MPU6050_I2C_Start();                                                /* 重复起始，转为读 */
    MPU6050_I2C_SendByte((MPU6050_ADDRESS << 1) | 1);                   /* 器件地址+读位 */
    MPU6050_I2C_WaitAck();
    data = MPU6050_I2C_RecvByte();
    MPU6050_I2C_SendAck(1);                                             /* 最后一字节回NACK */
    MPU6050_I2C_Stop();
    return data;
}

/*********************************************************************************************************************
 * 函 数 名：MPU6050_ReadRegs
 * 功    能：连续读多个寄存器（地址自动递增）
 * 参    数：reg=起始寄存器地址  buf=接收缓冲区  len=读取字节数
 ********************************************************************************************************************/
void MPU6050_ReadRegs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t i;
    MPU6050_I2C_Start();
    MPU6050_I2C_SendByte((MPU6050_ADDRESS << 1) | 0);
    MPU6050_I2C_WaitAck();
    MPU6050_I2C_SendByte(reg);
    MPU6050_I2C_WaitAck();
    MPU6050_I2C_Start();                                                /* 重复起始，转为读 */
    MPU6050_I2C_SendByte((MPU6050_ADDRESS << 1) | 1);
    MPU6050_I2C_WaitAck();
    for (i = 0; i < len; i++)
    {
        buf[i] = MPU6050_I2C_RecvByte();
        MPU6050_I2C_SendAck((i == (len - 1)) ? 1 : 0);                  /* 中间ACK，最后一字节NACK */
    }
    MPU6050_I2C_Stop();
}

/*********************************************************************************************************************
 * 函 数 名：MPU6050_Init
 * 功    能：初始化MPU6050（复位->唤醒->配置采样率/滤波/量程），并校验器件ID
 * 返 回 值：0=成功  1=失败（读不到ID，检查接线和上拉电阻）
 ********************************************************************************************************************/
uint8_t MPU6050_Init(void)
{
    /* GPIO端口上电（重复使能无副作用，防止工程中未初始化GPIOA） */
    DL_GPIO_enablePower(MPU6050_GPIO_PORT);
    delay_cycles(16);                                                   /* 上电稳定延时 */

    /* SCL/SDA初始化为输出并释放总线（PA0/PA1为开漏引脚，高电平靠外部上拉） */
    DL_GPIO_initDigitalOutput(MPU6050_SCL_PINCM);
    DL_GPIO_initDigitalOutput(MPU6050_SDA_PINCM);
    DL_GPIO_setPins(MPU6050_GPIO_PORT, MPU6050_SCL_PIN | MPU6050_SDA_PIN);
    DL_GPIO_enableOutput(MPU6050_GPIO_PORT, MPU6050_SCL_PIN | MPU6050_SDA_PIN);

    MPU6050_DELAY_MS(50);                                               /* 等待MPU6050上电稳定 */

    MPU6050_WriteReg(MPU6050_PWR_MGMT_1, 0x80);                         /* 复位芯片，所有寄存器恢复默认 */
    MPU6050_DELAY_MS(100);                                              /* 等待复位完成 */
    MPU6050_WriteReg(MPU6050_PWR_MGMT_1, 0x01);                         /* 解除睡眠，时钟源=X轴陀螺PLL(比内部RC稳定) */
    MPU6050_WriteReg(MPU6050_PWR_MGMT_2, 0x00);                         /* 六个轴全部使能，不待机 */
    MPU6050_WriteReg(MPU6050_SMPLRT_DIV, 0x04);                         /* 采样率=1kHz/(1+4)=200Hz */
    MPU6050_WriteReg(MPU6050_CONFIG, 0x03);                             /* DLPF低通滤波44Hz，抑制高频噪声 */
    MPU6050_WriteReg(MPU6050_GYRO_CONFIG, 0x18);                        /* 陀螺仪量程±2000°/s（改此值需同步改MPU6050_GYRO_SENS） */
    MPU6050_WriteReg(MPU6050_ACCEL_CONFIG, 0x10);                       /* 加速度计量程±8g（改此值需同步改MPU6050_ACCEL_SENS） */

    return (MPU6050_GetID() == 0x68) ? 0 : 1;                           /* 校验器件ID */
}

/*********************************************************************************************************************
 * 函 数 名：MPU6050_GetID
 * 功    能：读取器件ID（WHO_AM_I寄存器）
 * 返 回 值：正常固定返回0x68，其他值说明通讯异常
 ********************************************************************************************************************/
uint8_t MPU6050_GetID(void)
{
    return MPU6050_ReadReg(MPU6050_WHO_AM_I);
}

/*********************************************************************************************************************
 * 函 数 名：MPU6050_GetData
 * 功    能：一次突发读取14字节：三轴加速度+温度+三轴角速度（效率最高，推荐）
 * 参    数：data=数据结构体指针
 ********************************************************************************************************************/
void MPU6050_GetData(MPU6050_Data_t *data)
{
    uint8_t buf[14];
    MPU6050_ReadRegs(MPU6050_ACCEL_XOUT_H, buf, 14);                    /* 0x3B起连续14字节 */
    data->AccX  = (int16_t)((buf[0]  << 8) | buf[1]);                   /* 高8位在前，拼成有符号16位 */
    data->AccY  = (int16_t)((buf[2]  << 8) | buf[3]);
    data->AccZ  = (int16_t)((buf[4]  << 8) | buf[5]);
    data->Temp  = (int16_t)((buf[6]  << 8) | buf[7]);
    data->GyroX = (int16_t)((buf[8]  << 8) | buf[9]);
    data->GyroY = (int16_t)((buf[10] << 8) | buf[11]);
    data->GyroZ = (int16_t)((buf[12] << 8) | buf[13]);
}

/*********************************************************************************************************************
 * 函 数 名：MPU6050_GetAccel
 * 功    能：仅读取三轴加速度原始值
 ********************************************************************************************************************/
void MPU6050_GetAccel(int16_t *ax, int16_t *ay, int16_t *az)
{
    uint8_t buf[6];
    MPU6050_ReadRegs(MPU6050_ACCEL_XOUT_H, buf, 6);
    *ax = (int16_t)((buf[0] << 8) | buf[1]);
    *ay = (int16_t)((buf[2] << 8) | buf[3]);
    *az = (int16_t)((buf[4] << 8) | buf[5]);
}

/*********************************************************************************************************************
 * 函 数 名：MPU6050_GetGyro
 * 功    能：仅读取三轴角速度原始值
 ********************************************************************************************************************/
void MPU6050_GetGyro(int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t buf[6];
    MPU6050_ReadRegs(MPU6050_GYRO_XOUT_H, buf, 6);
    *gx = (int16_t)((buf[0] << 8) | buf[1]);
    *gy = (int16_t)((buf[2] << 8) | buf[3]);
    *gz = (int16_t)((buf[4] << 8) | buf[5]);
}

/*********************************************************************************************************************
 * 函 数 名：MPU6050_GetTemp
 * 功    能：读取芯片内部温度
 * 返 回 值：温度值，单位℃（换算公式来自数据手册：T = raw/340 + 36.53）
 ********************************************************************************************************************/
float MPU6050_GetTemp(void)
{
    uint8_t buf[2];
    int16_t raw;
    MPU6050_ReadRegs(MPU6050_TEMP_OUT_H, buf, 2);
    raw = (int16_t)((buf[0] << 8) | buf[1]);
    return (float)raw / 340.0f + 36.53f;
}

/*********************************************************************************************************************
 * 函 数 名：MPU6050_CalibrateGyro
 * 功    能：陀螺仪零偏校准。采集N次求平均作为零偏，之后姿态解算自动扣除
 * 参    数：sample_num=采样次数，推荐200（耗时约 sample_num*2ms）
 * 注    意：校准期间必须保持模块完全静止！建议上电初始化后立即调用
 ********************************************************************************************************************/
void MPU6050_CalibrateGyro(uint16_t sample_num)
{
    int32_t sum[3] = {0, 0, 0};
    int16_t gx, gy, gz;
    uint16_t i;

    if (sample_num == 0)
    {
        sample_num = 1;                                                 /* 防止除0 */
    }
    for (i = 0; i < sample_num; i++)
    {
        MPU6050_GetGyro(&gx, &gy, &gz);
        sum[0] += gx;
        sum[1] += gy;
        sum[2] += gz;
        MPU6050_DELAY_MS(2);                                            /* 间隔2ms，覆盖不同采样时刻 */
    }
    s_gyro_offset[0] = (float)sum[0] / (float)sample_num;               /* 计算平均值作为零偏 */
    s_gyro_offset[1] = (float)sum[1] / (float)sample_num;
    s_gyro_offset[2] = (float)sum[2] / (float)sample_num;
}

/*********************************************************************************************************************
 * 函 数 名：MPU6050_UpdateAttitude
 * 功    能：互补滤波姿态解算，融合陀螺仪(短期准)与加速度计(长期准)
 * 参    数：att=姿态结构体指针（首次调用前请清零）  dt=两次调用的时间间隔(秒)，如5ms周期填0.005f
 * 说    明：Pitch/Roll经过互补滤波不漂移；Yaw无磁力计参考，为纯积分，会缓慢漂移属正常现象
 * 注    意：必须以固定周期调用，且dt与实际周期一致，否则解算角度不准
 ********************************************************************************************************************/
void MPU6050_UpdateAttitude(MPU6050_Attitude_t *att, float dt)
{
    MPU6050_Data_t d;
    float gx, gy, gz;                                                   /* 角速度，单位°/s */
    float ax, ay, az;                                                   /* 加速度原始值(相对量，无需换算单位) */
    float pitch_acc, roll_acc;                                          /* 加速度计算出的角度 */
    const float K = 0.95f;                                              /* 互补滤波系数：陀螺占95%，加速度占5% */
    const float RAD2DEG = 57.29578f;                                    /* 弧度转角度 */

    MPU6050_GetData(&d);

    gx = ((float)d.GyroX - s_gyro_offset[0]) / MPU6050_GYRO_SENS;       /* 扣除零偏并换算成°/s */
    gy = ((float)d.GyroY - s_gyro_offset[1]) / MPU6050_GYRO_SENS;
    gz = ((float)d.GyroZ - s_gyro_offset[2]) / MPU6050_GYRO_SENS;
    ax = (float)d.AccX;
    ay = (float)d.AccY;
    az = (float)d.AccZ;

    /* 用重力分量计算姿态角：静止时准确，运动时受线性加速度干扰 */
    pitch_acc = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD2DEG;        /* 俯仰角（绕Y轴） */
    roll_acc  = atan2f(ay, az) * RAD2DEG;                               /* 横滚角（绕X轴） */

    /* 互补滤波：陀螺积分做主体（响应快），加速度做长期修正（消除积分漂移） */
    att->Pitch = K * (att->Pitch + gy * dt) + (1.0f - K) * pitch_acc;
    att->Roll  = K * (att->Roll  + gx * dt) + (1.0f - K) * roll_acc;
    att->Yaw  += gz * dt;                                               /* Yaw纯积分，无修正会漂移 */
}
