/**
 * @file    bsp_uart.c
 * @brief   UART 板级支持包实现 — UART0 阻塞式发送
 * @version 1.0
 * @date    2026-07-07
 */

#include "bsp_uart.h"
#include "Config/config_errors.h"

#include "ti_msp_dl_config.h"

/* ================================================================
 *  生命周期
 * ================================================================ */

int BSP_UART_Init(void)
{
    return ERR_OK;
}

int BSP_UART_DeInit(void)
{
    DL_UART_disable(VOFA_INST);
    return ERR_OK;
}

int BSP_UART_SelfTest(void)
{
    return BSP_UART_SendString("[BSP_UART] SelfTest OK\r\n");
}

/* ================================================================
 *  数据发送
 * ================================================================ */

int BSP_UART_SendByte(uint8_t byte)
{
    DL_UART_transmitDataBlocking(VOFA_INST, byte);
    return ERR_OK;
}

int BSP_UART_SendBuffer(const uint8_t *buf, uint16_t len)
{
    if (buf == NULL) {
        return ERR_PARAM;
    }
    for (uint16_t i = 0; i < len; i++) {
        DL_UART_transmitDataBlocking(VOFA_INST, buf[i]);
    }
    return ERR_OK;
}

int BSP_UART_SendString(const char *str)
{
    if (str == NULL) {
        return ERR_PARAM;
    }
    while (*str != '\0') {
        DL_UART_transmitDataBlocking(VOFA_INST, (uint8_t)*str);
        str++;
    }
    return ERR_OK;
}
