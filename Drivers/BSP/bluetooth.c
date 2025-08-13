#include "bluetooth.h"
#include "usart.h"
static char line[64];
static uint8_t p = 0;

void BT_RxByte(uint8_t b)
{
    if (b == '\r')
        return;
    if (b == '\n')
    {
        line[p] = 0;
        p = 0;
        // 处理命令

        // if (strncmp(line, "SETV ", 5) == 0)
        // {
        //     speed_set = atof(&line[5]);
        // }

        // 其它命令扩展
        return;
    }
    if (p < sizeof(line) - 1)
        line[p++] = b;
}
