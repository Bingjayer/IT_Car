#include "bluetooth.h"
#include "usart.h"
#include "control.h"
#include "string.h"
#include <stdlib.h>
#include <ctype.h>
#include <stdio.h>
static char line[64];
static uint8_t idx = 0;

/**
 * @brief 发送字符串到蓝牙模块
 * @param s 要发送的字符串
 */
static void bt_send(const char *s)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), 20);
}

/**
 * @brief 解析并执行蓝牙命令
 * @param cmd - 接收到的命令字符串
 */
static void bt_parse(char *cmd)
{
    if (strncmp(cmd, "MODE", 4) == 0)
    {
        char *p = cmd + 4;
        while (*p == ' ')
            p++;
        if (*p <= '2' && *p >= '0')
        {
            int m = atoi(p);
            Control_SetMode((uint8_t)m);
            bt_send("OK MODE\r\n");
        }
        else
            bt_send("ERR MODE\r\n");
    }
    else if (strncmp(cmd, "POSM", 4) == 0)
    {
        char *p = cmd + 4;
        while (*p == ' ')
            p++;
        if (*p)
        {
            float meters = (float)atof(p); // 将字符串转换为浮点数
            Control_SetPositionTargetMeters(meters);
            bt_send("OK POSM\r\n");
        }
        else
            bt_send("ERR POSM\r\n");
    }
    else if (strncmp(cmd, "POSP", 4) == 0)
    {
        char *p = cmd + 4;
        while (*p == ' ')
            p++;
        if (*p)
        {
            int pulses = strtol(p, NULL, 10); // 将字符串转换为整数
            Control_SetPositionTargetPulses((int32_t)pulses);
            bt_send("OK POSP\r\n");
        }
        else
            bt_send("ERR POSP\r\n");
    }
    else
    {
        bt_send("ERR UNKNOWN\r\n");
    }
}

/**
 * @brief 处理接收到的蓝牙数据字节
 * @param b - 接收到的字节
 */
void BT_RxByte(uint8_t b)
{
    if (b == '\r')
        return;
    if (b == '\n')
    {
        line[idx] = 0;
        if (idx > 0)
            bt_parse(line);
        idx = 0;
        return;
    }
    if (idx < sizeof(line) - 1)
        line[idx++] = (char)b;
}
