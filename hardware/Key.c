#include "zf_common_headfile.h"
#include "Key.h"

void Key_Init(void)
{
    gpio_init(B21, GPI, 0, GPI_PULL_UP);    /* KEY1: PB21 */
}
