/*********************************************************************************************************************
* MSPM0G3507 中断服务函数
* 基于逐飞库中断回调机制
********************************************************************************************************************/

#include "isr.h"
#include "42BL.h"

// ---- PIT 定时中断 ----
void TIMA0_IRQHandler(void) { pit_callback_list[0](0, pit_callback_ptr_list[0]); }
void TIMA1_IRQHandler(void) { pit_callback_list[1](0, pit_callback_ptr_list[1]); }
void TIMG0_IRQHandler(void) { pit_callback_list[2](0, pit_callback_ptr_list[2]); }
void TIMG6_IRQHandler(void) { if (pit_callback_list[3]) pit_callback_list[3](0, pit_callback_ptr_list[3]); StepMotor_TIM_ISR(); }
void TIMG7_IRQHandler(void) { pit_callback_list[4](0, pit_callback_ptr_list[4]); }
void TIMG8_IRQHandler(void) { pit_callback_list[5](0, pit_callback_ptr_list[5]); }
void TIMG12_IRQHandler(void) { pit_callback_list[6](0, pit_callback_ptr_list[6]); }

// ---- UART 中断 ----
void UART0_IRQHandler(void)
{
    switch (DL_UART_getPendingInterrupt(UART0))
    {
    case DL_UART_IIDX_TX:
        uart_callback_list[0](UART_INTERRUPT_STATE_TX, uart_callback_ptr_list[0]);
        break;
    case DL_UART_IIDX_RX:
        uart_callback_list[0](UART_INTERRUPT_STATE_RX, uart_callback_ptr_list[0]);
#if DEBUG_UART_USE_INTERRUPT
        debug_interrupr_handler();
#endif
        break;
    default: break;
    }
    DL_UART_clearInterruptStatus(UART0, UART0->CPU_INT.RIS);
}

void UART1_IRQHandler(void)
{
    switch (DL_UART_getPendingInterrupt(UART1))
    {
    case DL_UART_IIDX_TX:
        uart_callback_list[1](UART_INTERRUPT_STATE_TX, uart_callback_ptr_list[1]);
        break;
    case DL_UART_IIDX_RX:
        uart_callback_list[1](UART_INTERRUPT_STATE_RX, uart_callback_ptr_list[1]);
        wireless_module_uart_handler();
        break;
    default: break;
    }
    DL_UART_clearInterruptStatus(UART1, UART1->CPU_INT.RIS);
}

void UART2_IRQHandler(void)
{
    switch (DL_UART_getPendingInterrupt(UART2))
    {
    case DL_UART_IIDX_TX:
        uart_callback_list[2](UART_INTERRUPT_STATE_TX, uart_callback_ptr_list[2]);
        break;
    case DL_UART_IIDX_RX:
        uart_callback_list[2](UART_INTERRUPT_STATE_RX, uart_callback_ptr_list[2]);
        break;
    default: break;
    }
    DL_UART_clearInterruptStatus(UART2, UART2->CPU_INT.RIS);
}

void UART3_IRQHandler(void)
{
    switch (DL_UART_getPendingInterrupt(UART3))
    {
    case DL_UART_IIDX_TX:
        uart_callback_list[3](UART_INTERRUPT_STATE_TX, uart_callback_ptr_list[3]);
        break;
    case DL_UART_IIDX_RX:
        uart_callback_list[3](UART_INTERRUPT_STATE_RX, uart_callback_ptr_list[3]);
        break;
    default: break;
    }
    DL_UART_clearInterruptStatus(UART3, UART3->CPU_INT.RIS);
}

// ---- 外部中断 (GROUP1) ----
void GROUP1_IRQHandler(void)
{
    uint8_t exti_index = 0;
    uint8_t exti_event = 0;
    uint32_t register_temp = gpio_group[0]->CPU_INT.IIDX;

    if (register_temp)
    {
        exti_index = register_temp - 1;
        exti_event = (exti_index <= 15)
            ? ((gpio_group[0]->POLARITY15_0 >> ((exti_index % 16) * 2)) & 0x03)
            : ((gpio_group[0]->POLARITY31_16 >> ((exti_index % 16) * 2)) & 0x03);
        exti_callback_list[exti_index](exti_event, exti_callback_ptr_list[exti_index]);
    }
    else
    {
        register_temp = gpio_group[1]->CPU_INT.IIDX;
        if (register_temp)
        {
            exti_index = register_temp - 1;
            exti_event = (exti_index <= 15)
                ? ((gpio_group[1]->POLARITY15_0 >> ((exti_index % 16) * 2)) & 0x03)
                : ((gpio_group[1]->POLARITY31_16 >> ((exti_index % 16) * 2)) & 0x03);
            exti_callback_list[exti_index](exti_event, exti_callback_ptr_list[exti_index]);
        }
    }
}
