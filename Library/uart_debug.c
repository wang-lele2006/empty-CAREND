#include "uart_debug.h"
#include <stdio.h>
#include <rt_sys.h>

void UART_SendChar(char ch)
{
    uint32_t timeout = 5000;
    while (DL_UART_isTXFIFOFull(DEBUG_UART_INST)) {
        if (--timeout == 0) return;
    }
    DL_UART_transmitData(DEBUG_UART_INST, ch);
}

void UART_SendString(const char *str)
{
    while (*str) {
        UART_SendChar(*str++);
    }
}

void UART_SendInt(int32_t num)
{
    char buf[12];
    int i = 0;

    if (num == 0) {
        UART_SendChar('0');
        return;
    }

    if (num < 0) {
        UART_SendChar('-');
        num = -num;
    }

    while (num > 0) {
        buf[i++] = (num % 10) + '0';
        num /= 10;
    }

    while (i > 0) {
        UART_SendChar(buf[--i]);
    }
}

void UART_SendHex(uint8_t num)
{
    const char hex_chars[] = "0123456789ABCDEF";
    UART_SendChar(hex_chars[(num >> 4) & 0x0F]);
    UART_SendChar(hex_chars[num & 0x0F]);
}

void Debug_UART_PrintYaw(float yaw)
{
    int32_t yaw_i = (int32_t)(yaw * 10.0f);
    UART_SendString("Yaw:");
    UART_SendInt(yaw_i / 10);
    UART_SendChar('.');
    UART_SendInt((yaw_i < 0 ? -yaw_i : yaw_i) % 10);
    UART_SendString("\r\n");
}

void Debug_UART(float number)
{
    int32_t yaw_i = (int32_t)(number * 10.0f);
    UART_SendString("Sta:");
    UART_SendInt(yaw_i / 10);
    UART_SendChar('.');
    UART_SendInt((yaw_i < 0 ? -yaw_i : yaw_i) % 10);
    UART_SendString("\r\n");
}

void Debug_UART_PrintFloat(float val)
{
    int32_t val_i = (int32_t)(val * 100.0f);
    if (val_i < 0) {
        UART_SendChar('-');
        val_i = -val_i;
    }
    UART_SendInt(val_i / 100);
    UART_SendChar('.');
    int32_t frac = val_i % 100;
    if (frac < 10) {
        UART_SendChar('0');
    }
    UART_SendInt(frac);
    UART_SendString("\r\n");
}
