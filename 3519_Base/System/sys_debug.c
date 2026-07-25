/**
 * @file    sys_debug.c
 * @brief   调试日志系统实现
 * @version 1.0
 * @date    2026-07-07
 */

#include "sys_debug.h"
#include "BSP/bsp_uart.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* ---- 单条日志最大长度 (栈安全: 总栈 512 字节) ---- */
#define DEBUG_LOG_BUF_SIZE  128
#define DEBUG_JUSTFLOAT_TAIL_SIZE 4U
#define DEBUG_JUSTFLOAT_MAX_COUNT 31U

#if DEBUG_TEXT_LOG_ENABLED
static const char k_level_char[] = {
    [LOG_DEBUG] = 'D',
    [LOG_INFO]  = 'I',
    [LOG_WARN]  = 'W',
    [LOG_ERROR] = 'E',
    [LOG_FATAL] = 'F',
};
#endif

static const uint8_t k_justfloat_tail[DEBUG_JUSTFLOAT_TAIL_SIZE] = {
    0x00U, 0x00U, 0x80U, 0x7FU,
};

/** @brief Encode one bounded little-endian JustFloat frame. */
static int encode_float_frame(const float *data, uint8_t count,
                              uint8_t *frame, uint16_t capacity,
                              uint16_t *length)
{
    uint16_t data_length;
    uint16_t frame_length;

    if ((data == NULL) || (frame == NULL) || (length == NULL)) return ERR_PARAM;
    if ((count == 0U) || (count > DEBUG_JUSTFLOAT_MAX_COUNT)) return ERR_RANGE;
    data_length = (uint16_t)(count * sizeof(float));
    frame_length = (uint16_t)(data_length + DEBUG_JUSTFLOAT_TAIL_SIZE);
    if (capacity < frame_length) return ERR_RANGE;
    memcpy(frame, data, data_length);
    memcpy(&frame[data_length], k_justfloat_tail, DEBUG_JUSTFLOAT_TAIL_SIZE);
    *length = frame_length;
    return ERR_OK;
}

/* ================================================================
 *  生命周期
 * ================================================================ */

int Debug_Init(void)
{
    int ret = BSP_UART_Init();
    if (ret != ERR_OK) {
        return ret;
    }
#if DEBUG_TEXT_LOG_ENABLED
    return BSP_UART_SendString("\r\n=== Nuedc2026 Debug Console ===\r\n");
#else
    return ERR_OK;
#endif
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
    if ((level < LOG_DEBUG) || (level > LOG_FATAL)) return ERR_RANGE;

#if DEBUG_TEXT_LOG_ENABLED
    char    buf[DEBUG_LOG_BUF_SIZE];
    char   *p      = buf;
    size_t  remain = DEBUG_LOG_BUF_SIZE;
    int     written;

    char lc = k_level_char[level];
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

    return BSP_UART_SendBuffer((uint8_t *)buf, (uint16_t)(p - buf));
#else
    (void)tag;
    return ERR_OK;
#endif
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

#if DEBUG_TEXT_LOG_ENABLED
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

    return BSP_UART_SendBuffer((uint8_t *)buf, (uint16_t)written);
#else
    return ERR_OK;
#endif
}

/* ================================================================
 *  JustFloat 协议
 * ================================================================ */

int Debug_SendFloat(const float *data, uint8_t count)
{
    uint8_t frame[DEBUG_LOG_BUF_SIZE];
    uint16_t length;
    int ret;

    ret = encode_float_frame(data, count, frame, sizeof(frame), &length);
    if (ret != ERR_OK) return ret;
    return BSP_UART_SendBuffer(frame, length);
}

#ifdef INCLUDE_TESTS
int Debug_TestEncodeFloat(const float *data, uint8_t count, uint8_t *frame,
                          uint16_t capacity, uint16_t *length)
{
    return encode_float_frame(data, count, frame, capacity, length);
}
#endif
