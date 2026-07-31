/**
 * @file    sys_debug.c
 * @brief   调试日志系统实现
 * @version 1.0
 * @date    2026-07-07
 */

#include "sys_debug.h"
#include "BSP/bsp_uart.h"
#include "Config/config_errors.h"

#include <stdarg.h>
#include <stdio.h>

/* ---- 单条日志最大长度 (栈安全: 总栈 512 字节) ---- */
#define DEBUG_LOG_BUF_SIZE  128

static const char k_level_char[] = {
    [LOG_DEBUG] = 'D',
    [LOG_INFO]  = 'I',
    [LOG_WARN]  = 'W',
    [LOG_ERROR] = 'E',
    [LOG_FATAL] = 'F',
};

/* ================================================================
 *  生命周期
 * ================================================================ */

int Debug_Init(void)
{
    int ret = BSP_UART_Init();
    if (ret != ERR_OK) {
        return ret;
    }
    BSP_UART_SendString("\r\n=== Nuedc2026 Debug Console ===\r\n");
    return ERR_OK;
}

int Debug_DeInit(void)
{
    return BSP_UART_DeInit();
}

int Debug_SelfTest(void)
{
    return Debug_Log(LOG_INFO, "DEBUG", "SelfTest passed");
}

/* ================================================================
 *  文本日志
 * ================================================================ */

int Debug_Log(Log_Level_t level, const char *tag, const char *fmt, ...)
{
    if (fmt == NULL) {
        return ERR_PARAM;
    }

    char    buf[DEBUG_LOG_BUF_SIZE];
    char   *p      = buf;
    size_t  remain = DEBUG_LOG_BUF_SIZE;
    int     written;

    char lc = (level <= LOG_FATAL) ? k_level_char[level] : '?';
    written = snprintf(p, remain, "[%c] %s: ", lc,
                       (tag != NULL) ? tag : "?");
    if (written < 0) return ERR_FAULT;
    if ((size_t)written >= remain) {
        written = (int)(remain - 1);
    }
    p      += written;
    remain -= (size_t)written;

    va_list args;
    va_start(args, fmt);
    written = vsnprintf(p, remain, fmt, args);
    va_end(args);
    if (written < 0) return ERR_FAULT;
    if ((size_t)written >= remain) {
        written = (int)(remain - 1);
    }
    p      += written;
    remain -= (size_t)written;

    if (remain >= 2) {
        *p++ = '\r';
        *p++ = '\n';
    }

    int ret = BSP_UART_SendBuffer((uint8_t *)buf, (uint16_t)(p - buf));
    return (ret == ERR_BUSY) ? ERR_OK : ret;
}

int Debug_LogRaw(const uint8_t *data, uint16_t len)
{
    if (data == NULL) {
        return ERR_PARAM;
    }
    return BSP_UART_SendBuffer(data, len);
}

int Debug_Printf(const char *fmt, ...)
{
    if (fmt == NULL) {
        return ERR_PARAM;
    }

    char    buf[DEBUG_LOG_BUF_SIZE];
    int     written;

    va_list args;
    va_start(args, fmt);
    written = vsnprintf(buf, DEBUG_LOG_BUF_SIZE, fmt, args);
    va_end(args);
    if (written < 0) return ERR_FAULT;
    if (written >= DEBUG_LOG_BUF_SIZE) {
        written = DEBUG_LOG_BUF_SIZE - 1;
    }

    /* 追加 \r\n */
    if ((size_t)written + 2 <= DEBUG_LOG_BUF_SIZE) {
        buf[written]     = '\r';
        buf[written + 1] = '\n';
        written += 2;
    }

    int ret = BSP_UART_SendBuffer((uint8_t *)buf, (uint16_t)written);
    return (ret == ERR_BUSY) ? ERR_OK : ret;
}

/* ================================================================
 *  JustFloat 协议
 * ================================================================ */

int Debug_SendFloat(const float *data, uint8_t count)
{
    if (data == NULL || count == 0) {
        return ERR_PARAM;
    }

    return BSP_UART_SendBuffer((const uint8_t *)data,
                               (uint16_t)(count * sizeof(float)));
}
