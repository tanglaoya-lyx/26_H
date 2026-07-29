/*********************************************************************************************************************
 * ICM42688 六轴 IMU 驱动（软件 SPI 版 — 逐飞库 GPIO 位操作实现）
 *
 * 实现方式：GPIO 模拟 SPI 时序（位操作），风格与 MPU6050 软件 I2C 驱动一致
 * 引脚配置：SCLK=PB16  MOSI=PB15  MISO=PB7  CS=PB26（可在下方宏定义修改）
 * 详细接线、添加步骤、使用示例见 ICM42688.h 文件头注释
 *
 * ICM42688 相比 MPU6050 的优势：
 *   噪声更低（gyro 2.7mdps/√Hz vs 5mdps/√Hz）
 *   支持 1kHz ODR 低噪声模式
 *   内置 APEX 运动引擎（步数/倾斜/唤醒等，本驱动暂未使用）
 ********************************************************************************************************************/

#include "zf_common_headfile.h"
#include <math.h>                                   /* atan2f / sqrtf 姿态解算用 */
#include "ICM42688.h"

/* ==================== 引脚配置（按需修改） ====================
 * SCLK -> PB16  MOSI -> PB15  MISO -> PB7  CS -> PB26
 * 注意：换引脚时用逐飞库 gpio_pin_enum 枚举值 */
#define ICM42688_SCLK_PIN       B16
#define ICM42688_MOSI_PIN       B15
#define ICM42688_MISO_PIN       B7
#define ICM42688_CS_PIN         B26

/* ==================== 时序参数（按需修改） ==================== */
#define ICM42688_CPU_MHZ        80u                 /* CPU 主频(MHz)：逐飞模板默认 80MHz */
#define ICM42688_SPI_DELAY()    delay_cycles(20)    /* SPI 半周期延时：80MHz下约 0.25μs，SCLK≈2MHz */

/* 毫秒级延时：仅初始化和校准时使用 */
#define ICM42688_DELAY_MS(ms)   delay_cycles((uint32_t)(ms) * ICM42688_CPU_MHZ * 1000u)

/* ==================== 电平操作宏 ==================== */
#define ICM42688_W_SCLK(x)      gpio_set_level(ICM42688_SCLK_PIN, (x))
#define ICM42688_W_MOSI(x)      gpio_set_level(ICM42688_MOSI_PIN, (x))
#define ICM42688_W_CS(x)        gpio_set_level(ICM42688_CS_PIN, (x))
#define ICM42688_R_MISO()       gpio_get_level(ICM42688_MISO_PIN)

/* ==================== 内部变量 ==================== */
static uint8_t s_current_bank = 0;                  /* 当前 Bank，避免重复切换 */
static float   s_gyro_offset[3] = {0.0f, 0.0f, 0.0f}; /* 陀螺仪零偏校准值 */

/* ==================== 内部辅助：写单个 SPI 字节，返回读到的字节 ==================== */
static uint8_t ICM42688_SPI_Transfer(uint8_t tx_byte)
{
    uint8_t rx_byte = 0;
    uint8_t i;

    for (i = 0; i < 8; i++)
    {
        /* 先放 MOSI 数据（高位在前），从机在 SCK 上升沿采样 */
        ICM42688_W_MOSI((tx_byte & 0x80) ? 1 : 0);
        tx_byte <<= 1;

        ICM42688_SPI_DELAY();
        ICM42688_W_SCLK(1);                         /* SCK 上升沿：主机发出、从机采样 */
        ICM42688_SPI_DELAY();

        /* 在 SCK 上升沿后读 MISO */
        rx_byte <<= 1;
        if (ICM42688_R_MISO())
        {
            rx_byte |= 0x01;
        }

        ICM42688_W_SCLK(0);                         /* SCK 下降沿：准备下一位 */
        ICM42688_SPI_DELAY();
    }
    return rx_byte;
}

/*********************************************************************************************************************
 * 函 数 名：ICM42688_SelectBank
 * 功    能：切换寄存器 Bank（REG_BANK_SEL 在所有 Bank 中均可访问）
 * 参    数：bank  Bank 编号（0~4），所有基础寄存器均在 Bank 0
 * 说    明：若已在目标 Bank 则跳过写入
 ********************************************************************************************************************/
void ICM42688_SelectBank(uint8_t bank)
{
    if (bank == s_current_bank)
    {
        return;
    }

    ICM42688_W_CS(0);
    ICM42688_SPI_Transfer(ICM42688_REG_BANK_SEL);   /* 写 Bank 选择寄存器（bit7=0） */
    ICM42688_SPI_Transfer(bank);
    ICM42688_W_CS(1);

    s_current_bank = bank;
}

/*********************************************************************************************************************
 * 函 数 名：ICM42688_WriteReg
 * 功    能：写单个寄存器（确保在正确 Bank 中）
 * 参    数：reg=寄存器地址  data=写入的值
 ********************************************************************************************************************/
void ICM42688_WriteReg(uint8_t reg, uint8_t data)
{
    ICM42688_W_CS(0);
    ICM42688_SPI_Transfer(reg & 0x7F);              /* bit7=0 表示写 */
    ICM42688_SPI_Transfer(data);
    ICM42688_W_CS(1);
}

/*********************************************************************************************************************
 * 函 数 名：ICM42688_ReadReg
 * 功    能：读单个寄存器
 * 参    数：reg=寄存器地址
 * 返 回 值：寄存器的值
 ********************************************************************************************************************/
uint8_t ICM42688_ReadReg(uint8_t reg)
{
    uint8_t data;

    ICM42688_W_CS(0);
    ICM42688_SPI_Transfer(reg | 0x80);              /* bit7=1 表示读 */
    data = ICM42688_SPI_Transfer(0x00);             /* 发空字节，接收数据 */
    ICM42688_W_CS(1);

    return data;
}

/*********************************************************************************************************************
 * 函 数 名：ICM42688_ReadRegs
 * 功    能：连续读多个寄存器（地址自动递增）
 * 参    数：reg=起始寄存器地址  buf=接收缓冲区  len=读取字节数
 ********************************************************************************************************************/
void ICM42688_ReadRegs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t i;

    ICM42688_W_CS(0);
    ICM42688_SPI_Transfer(reg | 0x80);              /* bit7=1 表示读 */
    for (i = 0; i < len; i++)
    {
        buf[i] = ICM42688_SPI_Transfer(0x00);       /* 连续发空字节，读取数据 */
    }
    ICM42688_W_CS(1);
}

/*********************************************************************************************************************
 * 函 数 名：ICM42688_Init
 * 功    能：初始化 ICM42688（软复位→配置模式/量程/ODR），并校验器件 ID
 * 返 回 值：0=成功  1=失败（读不到 ID，检查接线）
 * 说    明：
 *   - 上电默认 Bank 0，全程在本函数内保持在 Bank 0 操作
 *   - Gyro + Accel 均为 Low Noise 模式、1kHz ODR
 *   - 陀螺仪 ±2000dps / 加速度计 ±16g
 ********************************************************************************************************************/
uint8_t ICM42688_Init(void)
{
    /* ---- 1. GPIO 初始化 ---- */
    gpio_init(ICM42688_SCLK_PIN, GPO, 0, GPO_PUSH_PULL); /* SCLK 推挽输出，空闲低 */
    gpio_init(ICM42688_MOSI_PIN, GPO, 0, GPO_PUSH_PULL); /* MOSI 推挽输出 */
    gpio_init(ICM42688_MISO_PIN, GPI, 0, GPI_PULL_UP);   /* MISO 浮空输入+上拉 */
    gpio_init(ICM42688_CS_PIN,   GPO, 1, GPO_PUSH_PULL); /* CS 推挽输出，初始高（未选中） */

    /* 释放总线，等待模块上电稳定 */
    ICM42688_W_SCLK(0);
    ICM42688_W_MOSI(0);
    ICM42688_W_CS(1);
    ICM42688_DELAY_MS(10);

    s_current_bank = 0;                             /* 上电默认 Bank 0 */

    /* ---- 2. 软复位 ---- */
    ICM42688_WriteReg(ICM42688_DEVICE_CONFIG, ICM42688_SOFT_RESET);
    ICM42688_DELAY_MS(15);                          /* 复位后等寄存器恢复默认值，≥1ms */

    /* ---- 3. 验证器件 ID ---- */
    if (ICM42688_ReadReg(ICM42688_WHO_AM_I) != 0x47)
    {
        return 1;                                   /* 器件不存在或接线错误 */
    }

    /* ---- 4. 电源模式：Gyro + Accel 均为 Low Noise ---- */
    ICM42688_WriteReg(ICM42688_PWR_MGMT0, ICM42688_PWR_MGMT0_LN);

    /* ---- 5. 陀螺仪：±2000dps，1kHz ODR ---- */
    ICM42688_WriteReg(ICM42688_GYRO_CONFIG0, ICM42688_GYRO_CONFIG0_VAL);

    /* ---- 6. 加速度计：±16g，1kHz ODR ---- */
    ICM42688_WriteReg(ICM42688_ACCEL_CONFIG0, ICM42688_ACCEL_CONFIG0_VAL);

    /* ---- 7. 等待传感器稳定（Gyro 从 OFF→LN 需 ≥45ms）---- */
    ICM42688_DELAY_MS(50);

    return 0;
}

/*********************************************************************************************************************
 * 函 数 名：ICM42688_GetID
 * 功    能：读取器件 ID（WHO_AM_I 寄存器）
 * 返 回 值：正常固定返回 0x47，其他值说明通讯异常
 ********************************************************************************************************************/
uint8_t ICM42688_GetID(void)
{
    return ICM42688_ReadReg(ICM42688_WHO_AM_I);
}

/*********************************************************************************************************************
 * 函 数 名：ICM42688_GetData
 * 功    能：一次突发读取 12 字节：三轴加速度 + 三轴角速度（效率最高，推荐）
 * 参    数：data=数据结构体指针
 * 说    明：从 ACCEL_DATA_X1 (0x1F) 起连续 12 字节，
 *         顺序：AX[15:8],AX[7:0], AY[15:8],AY[7:0], AZ[15:8],AZ[7:0],
 *                GX[15:8],GX[7:0], GY[15:8],GY[7:0], GZ[15:8],GZ[7:0]
 ********************************************************************************************************************/
void ICM42688_GetData(ICM42688_Data_t *data)
{
    uint8_t buf[12];

    ICM42688_ReadRegs(ICM42688_ACCEL_DATA_X1, buf, 12);

    /* 高位在前，拼成有符号 16 位 */
    data->AccX  = (int16_t)(((uint16_t)buf[0]  << 8) | buf[1]);
    data->AccY  = (int16_t)(((uint16_t)buf[2]  << 8) | buf[3]);
    data->AccZ  = (int16_t)(((uint16_t)buf[4]  << 8) | buf[5]);
    data->GyroX = (int16_t)(((uint16_t)buf[6]  << 8) | buf[7]);
    data->GyroY = (int16_t)(((uint16_t)buf[8]  << 8) | buf[9]);
    data->GyroZ = (int16_t)(((uint16_t)buf[10] << 8) | buf[11]);

    /* 温度单独读取 */
    data->Temp = 0;                                 /* 姿态解算页不需要温度，按需用 ICM42688_GetTemp() */
}

/*********************************************************************************************************************
 * 函 数 名：ICM42688_GetAccel
 * 功    能：仅读取三轴加速度原始值
 ********************************************************************************************************************/
void ICM42688_GetAccel(int16_t *ax, int16_t *ay, int16_t *az)
{
    uint8_t buf[6];

    ICM42688_ReadRegs(ICM42688_ACCEL_DATA_X1, buf, 6);

    *ax = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    *ay = (int16_t)(((uint16_t)buf[2] << 8) | buf[3]);
    *az = (int16_t)(((uint16_t)buf[4] << 8) | buf[5]);
}

/*********************************************************************************************************************
 * 函 数 名：ICM42688_GetGyro
 * 功    能：仅读取三轴角速度原始值
 ********************************************************************************************************************/
void ICM42688_GetGyro(int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t buf[6];

    ICM42688_ReadRegs(ICM42688_GYRO_DATA_X1, buf, 6);

    *gx = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    *gy = (int16_t)(((uint16_t)buf[2] << 8) | buf[3]);
    *gz = (int16_t)(((uint16_t)buf[4] << 8) | buf[5]);
}

/*********************************************************************************************************************
 * 函 数 名：ICM42688_GetTemp
 * 功    能：读取芯片内部温度
 * 返 回 值：温度值，单位 ℃
 ********************************************************************************************************************/
float ICM42688_GetTemp(void)
{
    uint8_t buf[2];
    int16_t raw;

    ICM42688_ReadRegs(ICM42688_TEMP_DATA1, buf, 2);
    raw = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);

    return (float)raw / ICM42688_TEMP_SENS + ICM42688_TEMP_OFFSET;
}

/*********************************************************************************************************************
 * 函 数 名：ICM42688_CalibrateGyro
 * 功    能：陀螺仪零偏校准。采集 N 次求平均作为零偏，之后姿态解算自动扣除
 * 参    数：sample_num=采样次数，推荐 200（耗时约 sample_num*2ms）
 * 注    意：校准期间必须保持模块完全静止！建议上电初始化后立即调用
 ********************************************************************************************************************/
void ICM42688_CalibrateGyro(uint16_t sample_num)
{
    int32_t sum[3] = {0, 0, 0};
    int16_t gx, gy, gz;
    uint16_t i;

    if (sample_num == 0)
    {
        sample_num = 1;                             /* 防止除0 */
    }

    for (i = 0; i < sample_num; i++)
    {
        ICM42688_GetGyro(&gx, &gy, &gz);
        sum[0] += gx;
        sum[1] += gy;
        sum[2] += gz;
        ICM42688_DELAY_MS(2);                       /* 间隔 2ms，覆盖不同采样时刻 */
    }

    s_gyro_offset[0] = (float)sum[0] / (float)sample_num;
    s_gyro_offset[1] = (float)sum[1] / (float)sample_num;
    s_gyro_offset[2] = (float)sum[2] / (float)sample_num;
}

/*********************************************************************************************************************
 * 函 数 名：ICM42688_UpdateAttitude
 * 功    能：互补滤波姿态解算，融合陀螺仪（短期准）与加速度计（长期准）
 * 参    数：att=姿态结构体指针（首次调用前请清零）  dt=两次调用的时间间隔(秒)，如 5ms 周期填 0.005f
 * 说    明：Pitch/Roll 经过互补滤波不漂移；Yaw 无磁力计参考，为纯积分，会缓慢漂移属正常现象
 * 注    意：必须以固定周期调用，且 dt 与实际周期一致，否则解算角度不准
 ********************************************************************************************************************/
void ICM42688_UpdateAttitude(ICM42688_Attitude_t *att, float dt)
{
    ICM42688_Data_t d;
    float gx, gy, gz;                               /* 角速度，单位 °/s */
    float ax, ay, az;                               /* 加速度原始值（相对量，无需换算单位） */
    float pitch_acc, roll_acc;                      /* 加速度计算出的角度 */
    const float K = 0.95f;                          /* 互补滤波系数：陀螺占 95%，加速度占 5% */
    const float RAD2DEG = 57.29578f;                /* 弧度转角度 */

    ICM42688_GetData(&d);

    /* 扣除零偏并换算成 °/s */
    gx = ((float)d.GyroX - s_gyro_offset[0]) / ICM42688_GYRO_SENS;
    gy = ((float)d.GyroY - s_gyro_offset[1]) / ICM42688_GYRO_SENS;
    gz = ((float)d.GyroZ - s_gyro_offset[2]) / ICM42688_GYRO_SENS;

    ax = (float)d.AccX;
    ay = (float)d.AccY;
    az = (float)d.AccZ;

    /* 用重力分量计算姿态角：静止时准确，运动时受线性加速度干扰 */
    pitch_acc = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD2DEG;  /* 俯仰角（绕 Y 轴） */
    roll_acc  = atan2f(ay, az) * RAD2DEG;                           /* 横滚角（绕 X 轴） */

    /* 互补滤波：陀螺积分做主体（响应快），加速度做长期修正（消除积分漂移） */
    att->Pitch = K * (att->Pitch + gy * dt) + (1.0f - K) * pitch_acc;
    att->Roll  = K * (att->Roll  + gx * dt) + (1.0f - K) * roll_acc;
    att->Yaw  += gz * dt;                           /* Yaw 纯积分，无修正会漂移 */
}
