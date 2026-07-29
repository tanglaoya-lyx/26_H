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
static volatile int g_motor_active = 0;     // 1=PID控制，0=电机失能（由中断检查）

volatile uint32_t g_systick_10ms = 0;

static void SysTick_10ms_Callback(uint32_t event, void *ptr)
{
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
int i = 3;
int main(void)
{
    clock_init(SYSTEM_CLOCK_80M);
    Key_Init();
    NRF24L01_Init();
    NRF24L01_TXMode();
    HC12_Init();
    Irtracking_Init();
    Motor_Init();

    pit_ms_init(PIT_TIM_G12, 10, SysTick_10ms_Callback, NULL);

    system_delay_ms(100);

    OLED_Init();

    uint8_t last_state = 0;  /* 上次发送的状态，初始未按下 */

    while (1)
    {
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


             //按键使能电机
              if (gpio_get_level(B21) == 0 )
      {
          i++;
          if (i % 2 != 0)
          {
              g_motor_active = 0;
              Motor_StopAll();
          }
         else
          {
              g_motor_active = 1;
          }
          while (gpio_get_level(B21) == 0);   // 等待按键释放
      }


     } 
    }
