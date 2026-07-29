#include <ti/devices/msp/msp.h>
#include <ti/driverlib/driverlib.h>
#include "zf_common_headfile.h"
#include "Buzzer.h"
void Buzzer_Init(void)
{
	gpio_init(A7, GPO, 1, GPO_PUSH_PULL);
}

void Buzzer_Set(void)
{
	gpio_set_level(A7, 0);
}
void Buzzer_Clear(void)
{
	gpio_set_level(A7, 1);
}