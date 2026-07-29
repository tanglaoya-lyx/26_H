/*********************************************************************************************************************
 * 42BL382.0-23A 步进电机驱动模块（DCC-100V3 驱动板）
 *
 * 适用平台          TI MSPM0G3507（天猛星）
 * 开发环境          Keil MDK 5.37+
 * 依赖              逐飞库 zf_driver_gpio / DL_TimerG
 *
 * ==================== 工作原理 ====================
 *   DCC-100V3 模块内置 TB67S 系列步进驱动芯片，接收 5 路控制信号：
 *     RST — 高电平=正常工作，低电平=芯片复位
 *     SLP — 高电平=正常工作，低电平=睡眠（低功耗）
 *     DCY — 高=快衰减（高速用），低=慢衰减（低速静音）
 *     DIR — 高=CCW / 低=CW，方向控制
 *     PWM — 步进脉冲输入，每个上升沿走 1 微步
 *
 *   MSPM0G3507 通过 TIMG6 硬件 PWM 模式在 PB27 输出步进脉冲：
 *     - 定时器时钟 = BUSCLK(80MHz) / 16 = 5MHz
 *     - PWM 频率 = 5MHz / 周期值 → 对应步进速度
 *     - LOAD 中断自动计数脉冲 → 到达目标脉冲数后自动停机
 *
 *   TIMG6 (CCP1/PB27) 与 26_H 项目现有资源无冲突：
 *     现有: TIMG0 用于 TB6612 PWM, TIMG8 用于编码器 QEI, TIMG12 用于软件编码器+PIT
 *     TIMG6 空闲，且 PB27 无其他功能占用
 *
 * ==================== RST/SLP 上电时序 ====================
 *   1. 使能 GPIO 电源
 *   2. 拉高 RST（退出复位）
 *   3. 延时 ~1ms
 *   4. 拉高 SLP（退出睡眠）
 *   5. 配置 DCY、DIR 信号
 *   6. 使能 TIMG6 PWM 输出
 *
 * ==================== 引脚接线（复用 26_H 逐飞库规范） ====================
 *   信号     MSPM0    IOMUX         类型
 *   RST      PB12     PINCM29/GPIO  推挽输出
 *   SLP      PB13     PINCM30/GPIO  推挽输出
 *   DCY      PB23     PINCM51/GPIO  推挽输出
 *   DIR      PB26     PINCM57/GPIO  推挽输出
 *   PWM      PB27     PINCM58/PF4   外设输出（TIMG6_CCP1）
 *
 * 移植自: D:\MSPM0G3507-project\步进电机\15_step_motor_2
 ********************************************************************************************************************/

#include "42BL.h"

/* ─────────────────────────────────────────────────────────────────
 * 定时器参数
 * ─────────────────────────────────────────────────────────────────
 * 时钟: 80MHz BUSCLK / 8 / 2 = 5MHz (divideRatio=8, prescale=1)
 * 周期范围: 800 ~ 65535
 * 频率范围: 5MHz/65535 ~ 5MHz/800 = 76.3Hz ~ 6250Hz
 * 速度范围: 76.3×0.05625 ~ 6250×0.05625 = 4.3°/s ~ 351.6°/s
 *
 * 周期值与速度换算:
 *   freq = speed(°/s) / 0.05625(°/pulse)
 *   period = 5,000,000 / freq
 *   例: speed=30°/s → freq=533Hz → period≈9381
 *   例: speed=60°/s → freq=1067Hz → period≈4688
 *   例: speed=360°/s → freq=6400Hz → period≈781 → 限幅到800
 * ───────────────────────────────────────────────────────────────── */
#define STEPMOTOR_TIMER               (TIMG6)
#define STEPMOTOR_TIMER_CLK_FREQ      (5000000u)   /* 5MHz = 80MHz / 8 / 2 */
#define STEPMOTOR_TIMER_CLK_DIV       DL_TIMER_CLOCK_DIVIDE_8
#define STEPMOTOR_TIMER_PRESCALE      (1u)          /* 配合/8得出 /16 = /8/(1+1) */
#define STEPMOTOR_PERIOD_DEFAULT      (10000u)     /* 初始周期(~8.9°/s)，启动后立即被 SetSpeed 覆盖 */
#define STEPMOTOR_PERIOD_MIN          (800u)       /* 最小周期(对应 ~352°/s) */
#define STEPMOTOR_PERIOD_MAX          (65535u)     /* 最大周期(对应 ~4.3°/s) */
#define STEPMOTOR_CCP_IDX             DL_TIMER_CC_1_INDEX   /* CCP1 = 通道1 */

/* ─────────────────────────────────────────────────────────────────
 * IOMUX 地址
 * 逐飞库 gpio_init() 内部使用映射表自动查找 IOMUX，
 * 但 PB27 作为 TIMG6_CCP1 外设输出，必须直接调用 DL_GPIO API
 * ───────────────────────────────────────────────────────────────── */
#define STEPMOTOR_PWM_IOMUX           (IOMUX_PINCM58)                     /* PB27 */
#define STEPMOTOR_PWM_IOMUX_FUNC      IOMUX_PINCM58_PF_TIMG6_CCP1        /* AF4 */

/* ─────────────────────────────────────────────────────────────────
 * GPIO 引脚名称（逐飞库格式）
 * ───────────────────────────────────────────────────────────────── */
#define STEPMOTOR_RST_PIN             (B12)   /* 复位，高有效 */
#define STEPMOTOR_SLP_PIN             (B13)   /* 睡眠，高有效 */
#define STEPMOTOR_DCY_PIN             (B23)   /* 衰减模式 */
#define STEPMOTOR_DIR_PIN             (B26)   /* 方向 */

/* ─────────────────────────────────────────────────────────────────
 * 内部状态变量
 * ───────────────────────────────────────────────────────────────── */
static volatile uint32_t s_pulses_remain = 0;   /* 剩余脉冲数（ISR 中递减） */
static volatile uint8_t  s_running       = 0;   /* 运行状态：1=旋转中，0=停止 */
static           float   s_speed         = 60.0f;  /* 当前角速度 °/s */
static           uint8_t s_dir           = 0;   /* 当前方向 */

/* =================================================================
 * 函 数 名：StepMotor_Init
 * 功    能：初始化 DCC-100V3 驱动模块
 * 说    明：1. 逐飞库 gpio_init 配置 RST/SLP/DCY/DIR 为推挽输出
 *           2. 手动 DL_GPIO API 配置 PB27 为 TIMG6_CCP1 外设输出
 *           3. 使能 TIMG6 电源、配置 PWM 模式、使能 LOAD 中断
 *           4. 默认状态：RST=H, SLP=H, DCY=H(快衰减), DIR=L(CW), TIMG6 停止
 * 调用位置：应在 main() 中 clock_init() 之后调用一次
 * ================================================================= */
void StepMotor_Init(void)
{
    /* ── 1. GPIO 初始化（RST/SLP/DCY/DIR，使用逐飞库 API）── */
    /* RST=1: 退出复位，芯片正常工作 */
    gpio_init(STEPMOTOR_RST_PIN, GPO, 1, GPO_PUSH_PULL);

    /* SLP=1: 退出睡眠模式，芯片正常工作 */
    gpio_init(STEPMOTOR_SLP_PIN, GPO, 1, GPO_PUSH_PULL);

    /* DCY=1: 默认快衰减（高速场景适用） */
    gpio_init(STEPMOTOR_DCY_PIN, GPO, 1, GPO_PUSH_PULL);

    /* DIR=0: 默认方向 CW（正转） */
    gpio_init(STEPMOTOR_DIR_PIN, GPO, 0, GPO_PUSH_PULL);

    /* ── 2. PB27 配置为 TIMG6_CCP1 外设输出 ── */
    DL_GPIO_initPeripheralOutputFunction(
        STEPMOTOR_PWM_IOMUX, STEPMOTOR_PWM_IOMUX_FUNC);
    DL_GPIO_enableOutput(GPIOB, DL_GPIO_PIN_27);

    /* ── 3. 使能 TIMG6 电源 ── */
    DL_TimerG_enablePower(STEPMOTOR_TIMER);
    delay_cycles(16);  /* 电源稳定等待 */

    /* ── 4. 配置 TIMG6 时钟 ── */
    {
        DL_TimerG_ClockConfig clock_cfg = {
            .clockSel    = DL_TIMER_CLOCK_BUSCLK,
            .divideRatio = STEPMOTOR_TIMER_CLK_DIV,   /* /8 */
            .prescale    = STEPMOTOR_TIMER_PRESCALE   /* /2 → 合计/16 → 5MHz */
        };
        DL_TimerG_setClockConfig(STEPMOTOR_TIMER, &clock_cfg);
    }

    /* ── 5. 配置 PWM 模式（边沿对齐、向上计数）── */
    {
        DL_TimerG_PWMConfig pwm_cfg = {
            .pwmMode           = DL_TIMER_PWM_MODE_EDGE_ALIGN_UP,
            .period            = STEPMOTOR_PERIOD_DEFAULT,
            .isTimerWithFourCC = false,
            .startTimer        = DL_TIMER_STOP          /* 等用户调用 Start() 再启动 */
        };
        DL_TimerG_initPWMMode(STEPMOTOR_TIMER, &pwm_cfg);
    }

    /* ── 6. 计数器控制与 CCP 输出配置 ── */
    /* 设置 CCP1 控制计数器的零/加载条件 */
    DL_TimerG_setCounterControl(STEPMOTOR_TIMER,
        DL_TIMER_CZC_CCCTL1_ZCOND,
        DL_TIMER_CAC_CCCTL1_ACOND,
        DL_TIMER_CLC_CCCTL1_LCOND);

    /* CCP1 输出控制：初始低、不反相、由功能值驱动 */
    DL_TimerG_setCaptureCompareOutCtl(STEPMOTOR_TIMER,
        DL_TIMER_CC_OCTL_INIT_VAL_LOW,
        DL_TIMER_CC_OCTL_INV_OUT_DISABLED,
        DL_TIMER_CC_OCTL_SRC_FUNCVAL,
        STEPMOTOR_CCP_IDX);

    /* CCP 更新方式：立即生效（速度变化时实时响应） */
    DL_TimerG_setCaptCompUpdateMethod(STEPMOTOR_TIMER,
        DL_TIMER_CC_UPDATE_METHOD_IMMEDIATE,
        STEPMOTOR_CCP_IDX);

    /* 初始占空比 50%（周期的一半作为比较值） */
    DL_TimerG_setCaptureCompareValue(STEPMOTOR_TIMER,
        STEPMOTOR_PERIOD_DEFAULT / 2, STEPMOTOR_CCP_IDX);

    /* CCP1 方向：输出 */
    DL_TimerG_setCCPDirection(STEPMOTOR_TIMER, DL_TIMER_CC1_OUTPUT);

    /* ── 7. 使能 TIMG6 时钟并开启 LOAD 中断 ── */
    DL_TimerG_enableClock(STEPMOTOR_TIMER);

    /* 仅使能 LOAD 中断：每次计数器重载到零时触发 → 1 步脉冲完成 */
    DL_TimerG_enableInterrupt(STEPMOTOR_TIMER,
        DL_TIMER_INTERRUPT_LOAD_EVENT);

    /* ── 8. NVIC 开启 TIMG6 中断 ── */
    NVIC_ClearPendingIRQ(TIMG6_INT_IRQn);
    NVIC_EnableIRQ(TIMG6_INT_IRQn);
}

/* =================================================================
 * 函 数 名：StepMotor_SetDir
 * 功    能：设置电机旋转方向
 * 参    数：dir — STEPMOTOR_DIR_CW(0) 或 STEPMOTOR_DIR_CCW(1)
 * 说    明：DIR 信号电平要在 STEP 脉冲上升沿前稳定（>5μs），
 *          SetDir() 后不要立即 Start()，建议至少间隔 1 个控制周期
 * ================================================================= */
void StepMotor_SetDir(uint8_t dir)
{
    s_dir = dir;
    if (dir == STEPMOTOR_DIR_CW)
    {
        gpio_low(STEPMOTOR_DIR_PIN);    /* DIR=L → CW */
    }
    else
    {
        gpio_high(STEPMOTOR_DIR_PIN);   /* DIR=H → CCW */
    }
}

/* =================================================================
 * 函 数 名：StepMotor_SetSpeed
 * 功    能：设置电机角速度（°/秒）
 * 参    数：deg_per_sec — 目标角速度，范围 2.0 ~ 360.0 °/s
 * 说    明：通过修改 TIMG6 周期值实现变频调速
 *          定时器周期 = 5MHz / (速度 / 0.05625°)
 *          越高速 → 周期越小 → PWM 频率越高 → 步进越快
 *
 *          可在线调用：如果电机正在运行，下次 LOAD 中断立即生效
 * ================================================================= */
void StepMotor_SetSpeed(float deg_per_sec)
{
    /* 限幅 */
    if (deg_per_sec < STEPMOTOR_MIN_SPEED_DPS)
        deg_per_sec = STEPMOTOR_MIN_SPEED_DPS;
    if (deg_per_sec > STEPMOTOR_MAX_SPEED_DPS)
        deg_per_sec = STEPMOTOR_MAX_SPEED_DPS;

    s_speed = deg_per_sec;

    /* 频率 = 速度 / 每脉冲角度 */
    uint32_t freq = (uint32_t)(deg_per_sec / STEPMOTOR_DEG_PER_PULSE);
    if (freq == 0) freq = 1;  /* 防止除零 */

    /* 周期 = 定时器时钟频率 / 目标频率 */
    uint32_t period = STEPMOTOR_TIMER_CLK_FREQ / freq;

    /* 限幅到硬件允许范围 */
    if (period > STEPMOTOR_PERIOD_MAX) period = STEPMOTOR_PERIOD_MAX;
    if (period < STEPMOTOR_PERIOD_MIN) period = STEPMOTOR_PERIOD_MIN;

    /* 更新 TIMG6 周期值和占空比（50%） */
    DL_TimerG_setLoadValue(STEPMOTOR_TIMER, period);
    DL_TimerG_setCaptureCompareValue(STEPMOTOR_TIMER,
        period / 2, STEPMOTOR_CCP_IDX);
}

/* =================================================================
 * 函 数 名：StepMotor_SetDecay
 * 功    能：设置电流衰减模式
 * 参    数：decay — STEPMOTOR_DECAY_FAST(1) 快衰减 / STEPMOTOR_DECAY_SLOW(0) 慢衰减
 * 说    明：高速（>120°/s）建议快衰减；低速（<60°/s）建议慢衰减更安静
 * ================================================================= */
void StepMotor_SetDecay(uint8_t decay)
{
    if (decay)
    {
        gpio_high(STEPMOTOR_DCY_PIN);   /* DCY=H → 快衰减 */
    }
    else
    {
        gpio_low(STEPMOTOR_DCY_PIN);    /* DCY=L → 慢衰减 */
    }
}

/* =================================================================
 * 函 数 名：StepMotor_RotateAngle
 * 功    能：旋转指定角度（非阻塞）
 * 参    数：angle_deg — 目标角度（度）
 *                   +N = 沿当前方向旋转 N 度
 *                   -N = 反方向旋转 N 度
 * 说    明：1. 计算所需脉冲数 = |angle| / 0.05625°
 *           2. 如果 angle < 0，自动反向
 *           3. 启动 TIMG6 → ISR 每完成 1 步递减计数 → 到零自动停机
 *           4. 非阻塞：调用后立即返回，轮询 IsRunning() 判断完成
 * ================================================================= */
void StepMotor_RotateAngle(float angle_deg)
{
    /* 如果上次旋转还在进行，先停止 */
    if (s_running)
    {
        DL_Timer_stopCounter(STEPMOTOR_TIMER);
        s_running = 0;
    }

    /* 负角度 → 反方向 */
    if (angle_deg < 0)
    {
        angle_deg = -angle_deg;
        StepMotor_SetDir(s_dir ^ 1);    /* 切换方向 */
    }

    /* 计算脉冲数 */
    uint32_t pulses = (uint32_t)(angle_deg / STEPMOTOR_DEG_PER_PULSE);
    if (pulses > 0)
    {
        s_pulses_remain = pulses;
        s_running       = 1;

        /* 清除中断挂起，启动定时器 */
        NVIC_ClearPendingIRQ(TIMG6_INT_IRQn);
        DL_Timer_startCounter(STEPMOTOR_TIMER);
    }
}

/* =================================================================
 * 函 数 名：StepMotor_Start
 * 功    能：启动连续旋转（不自动停）
 * 说    明：必须先调用 SetSpeed() + SetDir() 设定速度和方向
 *          调用 Stop() 停止
 * ================================================================= */
void StepMotor_Start(void)
{
    s_pulses_remain = 0;    /* 剩余=0 表示不限制步数 */
    s_running       = 1;

    NVIC_ClearPendingIRQ(TIMG6_INT_IRQn);
    DL_Timer_startCounter(STEPMOTOR_TIMER);
}

/* =================================================================
 * 函 数 名：StepMotor_Stop
 * 功    能：停止 PWM 输出
 * 说    明：TIMG6 停止后 CCP 输出保持低电平，电机锁轴（DCC-100V3 不断电）
 *          如需完全释放电机，请调用 EmergencyStop()
 * ================================================================= */
void StepMotor_Stop(void)
{
    DL_Timer_stopCounter(STEPMOTOR_TIMER);
    s_pulses_remain = 0;
    s_running       = 0;
}

/* =================================================================
 * 函 数 名：StepMotor_EmergencyStop
 * 功    能：紧急停止 → 关闭 TIMG6 → 拉低 SLP → 拉低 RST
 * 说    明：电机完全失电，不锁轴，可用于紧急情况或低功耗待机
 *          恢复时需重新调用 StepMotor_Init() 或手动拉高 RST+SLP
 * ================================================================= */
void StepMotor_EmergencyStop(void)
{
    DL_Timer_stopCounter(STEPMOTOR_TIMER);
    s_pulses_remain = 0;
    s_running       = 0;

    gpio_low(STEPMOTOR_SLP_PIN);   /* 进入睡眠 */
    gpio_low(STEPMOTOR_RST_PIN);   /* 复位 */
}

/* =================================================================
 * 函 数 名：StepMotor_IsRunning
 * 功    能：查询电机是否正在旋转
 * 返回值：1 = 旋转中，0 = 已停止
 * ================================================================= */
uint8_t StepMotor_IsRunning(void)
{
    return s_running;
}

/* =================================================================
 * 函 数 名：StepMotor_GetRemainingPulses
 * 功    能：查询 RotateAngle 模式下剩余脉冲数
 * 返回值：剩余脉冲数（0 = 已转完或非角度模式）
 * ================================================================= */
uint32_t StepMotor_GetRemainingPulses(void)
{
    return s_pulses_remain;
}

/* =================================================================
 * 函 数 名：StepMotor_TIM_ISR
 * 功    能：TIMG6 LOAD 中断服务函数
 * 说    明：由 isr.c 的 TIMG6_IRQHandler() 统一调度调用
 *          每个 LOAD 事件 = 1 步脉冲完成
 *          - 如果 s_pulses_remain > 0 → 递减，到 0 时自动停机
 *          - 如果 s_pulses_remain == 0 → 连续模式，不自动停机
 * ================================================================= */
void StepMotor_TIM_ISR(void)
{
    switch (DL_Timer_getPendingInterrupt(STEPMOTOR_TIMER))
    {
    case DL_TIMER_IIDX_LOAD:
    {
        if (s_pulses_remain > 0)
        {
            s_pulses_remain--;
            if (s_pulses_remain == 0)
            {
                /* 目标脉冲数达到 → 自动停止 */
                DL_Timer_stopCounter(STEPMOTOR_TIMER);
                s_running = 0;
            }
        }
        /* s_pulses_remain == 0 → 连续旋转模式，不自动停 */
        break;
    }

    default:
        break;
    }
}
