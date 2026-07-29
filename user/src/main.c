#include "zf_common_headfile.h"
#include "NRF24L01.h"
#include "Key.h"
#include "HC12.h"
#include "Buzzer.h"
#include "Encoder_PID.h"
#include "ICM42688.h"
#include "IR_Tracking.h"
#include "Motor_PID.h"
#include "Motor.h"
#include "OLED.h"
#include "TB6612.h"
#include "TIM.h"
#include "vofa.h"
//#include "42BL.h"
static volatile int g_motor_active = 0;     // 1=PID控制，0=电机失能（由中断检查）
int start_flag = 0;         //开始功能标志位
int running_flag = 0;       //运行标志位
int time_sign = 0;          //计时开始标志位
int Question = 0;           //题号
uint8_t key = 0;            //按键键码值
int time_ms = 0;            //计时变量    
int high_change = 0;        //步进转过的角度
int32  dist_mm = 0;             //小球偏移距离 
volatile uint32_t g_systick_10ms = 0;
int i = 3;

//小车跑步v
void Q1(void)
{
    static uint8_t phase  = 0;   /* 0=待启动, 1=运行中, 2=已完成 */
    time_sign = 1;
    int32  pos2;

    OLED_ShowString(1, 1, "start 1");

    switch (phase)
    {
        case 0:   /* ---- 初始化：清零编码器，清零时间，启动电机 ---- */
            Motor1_ClearPosition();
            Motor2_ClearPosition();
            time_ms = 0;
            phase = 1;
            break;

        case 1:   /* ---- 运行中：读取距离，判断停止 ---- */
            pos2 = Motor2_GetPosition();
            if (pos2 < 0) pos2 = -pos2;            /* 取绝对值 */

            /* 脉冲 → 毫米: mm = pulses * 180 / 588 (CCS 标定值) */
            dist_mm = pos2 * 180 / 588;              //根据实际值调整

            OLED_ShowString(2, 1, "Dist:");
            OLED_ShowNum(2, 6, (uint32)(dist_mm / 10), 3);  /* 整数 cm */
            OLED_ShowString(2, 9, ".");
            OLED_ShowNum(2, 10, (uint32)(dist_mm % 10), 1);  /* 小数 mm→mm */
            OLED_ShowString(2, 11, "cm ");

            if (dist_mm >= 1500)                    /* 150cm = 1500mm */
            {
                time_sign = 0;
                g_motor_active = 0;              /* 停止 PID 输出 */
                Motor_StopAll();                    /* 刹车 */
                OLED_Clear();
                
                OLED_ShowString(3, 2, "s");
                phase = 2;
            }
            break;

        case 2:   /* ---- 完成 ---- */
        OLED_ShowNum(1, 2, (uint32)(time_ms/1000), 2);
        break;

        default:break;
    }
}

//静止动球
void Q2(void)
{
    int time_target = 0;
    OLED_ShowString(1, 1, "start 2");
    //dist_mm = 视觉得到
    if (dist_mm!=0)
    {
        time_sign = 1;
        time_target = Balance_CalcB(dist_mm);
        if(time_ms == time_target)//步进电机转过一个微小角度

    }
    
    
}

//直线载球跑
void Q3(void)
{
    static uint8_t phase  = 0;   /* 0=待启动, 1=运行中, 2=已完成 */
    int32  pos2;
    
    OLED_ShowString(1, 1, "start 3");

    switch (phase)
    {
        case 0:   /* ---- 初始化：清零编码器，启动电机 ---- */
            Motor1_ClearPosition();
            Motor2_ClearPosition();
            g_motor_active = 1;                     /* 使能 PID 循迹 */
            phase = 1;
            break;

        case 1:   /* ---- 运行中：读取距离，判断停止 ---- */
            pos2 = Motor2_GetPosition();
            if (pos2 < 0) pos2 = -pos2;            /* 取绝对值 */

            /* 脉冲 → 毫米: mm = pulses * 180 / 588 (CCS 标定值) */
            dist_mm = pos2 * 180 / 588;            //根据实际值调整

            OLED_ShowString(2, 1, "Dist:");
            OLED_ShowNum(2, 6, (uint32)(dist_mm / 10), 3);  /* 整数 cm */
            OLED_ShowString(2, 9, ".");
            OLED_ShowNum(2, 10, (uint32)(dist_mm % 10), 1);  /* 小数 mm→mm */
            OLED_ShowString(2, 11, "cm ");

            if (dist_mm >= 1500)                    /* 150cm = 1500mm */
            {
                g_motor_active = 0;                 /* 停止 PID 输出 */
                Motor_StopAll();                    /* 刹车 */
                phase = 2;
            }
            break;

        case 2:   /* ---- 完成 ---- */
            OLED_ShowString(2, 1, "Done:150cm   ");
            break;
    }
}

//小车载球固定位置跑圈
void Q4(void)
{
    OLED_ShowString(1, 1, "start 4");
    int32  pos2;

    switch (phase)
    {
        case 0:   /* ---- 初始化：清零编码器，启动电机 ---- */
            Motor1_ClearPosition();
            Motor2_ClearPosition();
            g_motor_active = 1;                     /* 使能 PID 循迹 */
            phase = 1;
            break;

        case 1:   /* ---- 运行中：读取距离，判断停止 ---- */
            pos2 = Motor2_GetPosition();
            if (pos2 < 0) pos2 = -pos2;            /* 取绝对值 */
            dist_mm = pos2 * 180 / 588;        //根据实际值调整
            if (dist_mm >= 550000 && Black_Check())                    
            {
                g_motor_active = 0;                 /* 停止 PID 输出 */
                Motor_StopAll();                    /* 刹车 */
                phase = 2;
            }
            break;

        case 2:   /* ---- 完成 ---- */
            /*似乎没有结束任务*/
            break;
    }
}

//小车载球随机位置跑圈
void Q5(void)
{
    OLED_ShowString(1, 1, "start 5");

    OLED_ShowString(1, 1, "start 4");
    int32  pos2;

    switch (phase)
    {
        case 0:   /* ---- 初始化：清零编码器，启动电机 ---- */
            Motor1_ClearPosition();
            Motor2_ClearPosition();
            g_motor_active = 1;                     /* 使能 PID 循迹 */
            phase = 1;
            break;

        case 1:   /* ---- 运行中：读取距离，判断停止 ---- */
            pos2 = Motor2_GetPosition();
            if (pos2 < 0) pos2 = -pos2;            /* 取绝对值 */
            dist_mm = pos2 * 180 / 588;        //根据实际值调整
            if (dist_mm >= 550000 && Black_Check())                    
            {
                g_motor_active = 0;                 /* 停止 PID 输出 */
                Motor_StopAll();                    /* 刹车 */
                phase = 2;
            }
            break;

        case 2:   /* ---- 完成 ---- */
            /*似乎没有结束任务*/
            break;
    }
}

//中断函数
static void SysTick_10ms_Callback(uint32_t event, void *ptr)
{
    if(time_sign)time_ms+=10;
    (void)event;
    (void)ptr;
    error = Track_GetError();
    out = Kp * error + Kd * (error - last_error);
    last_error = error;
    left_speed  = base_speed - out;
    right_speed = base_speed + out;

    if (g_motor_active)
    {
        Motor_SetSpeed(left_speed, right_speed);
    }
    g_systick_10ms++;
}


int main(void)
{
    clock_init(SYSTEM_CLOCK_80M);
    Key_Init();
    NRF24L01_Init();
    NRF24L01_TXMode();
    HC12_Init();
    Irtracking_Init();
    Motor_Init();
    //StepMotor_Init();

    pit_ms_init(PIT_TIM_G12, 10, SysTick_10ms_Callback, NULL);

    system_delay_ms(100);

    OLED_Init();

    uint8_t last_state = 0;  /* 上次发送的状态，初始未按下 */

    while (1)
    {
        key = Key_Scan();
        if (key == KEY0_VALUE)
        {
            start_flag = 1;
        }

        while (start_flag == 1)
        {
            switch (Question)
            {
                case 1: Q1(); break;
                case 2: Q2(); break;
                case 3: Q3(); break;
                case 4: Q4(); break;
                case 5: Q5(); break;
                default: break;
            }

            key = Key_Scan();
            switch (key)
            {
                case KEY1_VALUE:
                    Question++;
                    if (Question >= 6) Question = 1;
                    break;
                case KEY2_VALUE:
                    running_flag = 1;
                    break;
                default:
                    break;
            }
            /*
        uint8_t x1=gpio_get_level(B25);
        uint8_t x2=gpio_get_level(B18);
        uint8_t x3=gpio_get_level(B22);
        uint8_t x4=gpio_get_level(A30);
        uint8_t x5=gpio_get_level(B0);
        uint8_t x6=gpio_get_level(B1);
        uint8_t x7=gpio_get_level(B10);
        uint8_t x8=gpio_get_level(B14);


        OLED_ShowSignedNum(2,1,error,4);//循迹误差显示
        OLED_ShowNum(1,1,x1,1);
        OLED_ShowNum(1,2,x2,1);                   OLED_ShowNum(1,1,x1,1);
        OLED_ShowNum(1,3,x3,1);
        OLED_ShowNum(1,4,x4,1);
        OLED_ShowNum(1,5,x5,1);
        OLED_ShowNum(1,6,x6,1);
        OLED_ShowNum(1,7,x7,1);
        OLED_ShowNum(1,8,x8,1);
        */
#if 0   /* ========== 步进电机演示（已禁用） ========== */
        {
            static uint8_t  s_demo_phase    = 0;
            static uint32_t s_delay_tick    = 0;

            OLED_ShowString(4, 1, "Step:");

            switch (s_demo_phase)
            {
            case 0:
                StepMotor_SetDir(STEPMOTOR_DIR_CW);
                StepMotor_SetDecay(STEPMOTOR_DECAY_SLOW);
                StepMotor_SetSpeed(60.0f);
                StepMotor_RotateAngle(90.0f);
                OLED_ShowString(4, 6, "CW 90   ");
                s_demo_phase = 2;
                break;

            case 1:
                StepMotor_SetDir(STEPMOTOR_DIR_CCW);
                StepMotor_SetDecay(STEPMOTOR_DECAY_SLOW);
                StepMotor_SetSpeed(60.0f);
                StepMotor_RotateAngle(90.0f);
                OLED_ShowString(4, 6, "CCW 90  ");
                s_demo_phase = 3;
                break;

            case 2:
                if (!StepMotor_IsRunning())
                {
                    OLED_ShowString(4, 6, "OK, wait");
                    s_delay_tick = g_systick_10ms;
                    s_demo_phase = 4;
                }
                else
                {
                    OLED_ShowSignedNum(4, 6, (int32)StepMotor_GetRemainingPulses(), 6);
                }
                break;

            case 3:
                if (!StepMotor_IsRunning())
                {
                    OLED_ShowString(4, 6, "OK, wait");
                    s_delay_tick = g_systick_10ms;
                    s_demo_phase = 5;
                }
                else
                {
                    OLED_ShowSignedNum(4, 6, (int32)StepMotor_GetRemainingPulses(), 6);
                }
                break;

            case 4:
                if (g_systick_10ms - s_delay_tick >= 200)
                    s_demo_phase = 1;
                OLED_ShowString(4, 6, "delay 2s");
                break;

            case 5:
                if (g_systick_10ms - s_delay_tick >= 200)
                    s_demo_phase = 0;
                OLED_ShowString(4, 6, "delay 2s");
                break;
            }
        }
#endif  /* ========== 步进电机演示结束 ========== */


        }
    }
}
