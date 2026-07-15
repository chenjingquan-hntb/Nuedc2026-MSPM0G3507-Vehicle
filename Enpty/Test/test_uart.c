/**
 * @file  test_uart.c
 * @brief UART DMA transport boundary tests
 */

#ifdef INCLUDE_TESTS

#include "test_uart.h"

#include <stddef.h>

#include "BSP/bsp_uart.h"
#include "Config/config_errors.h"

static int test_entry_checks(void)
{
    uint8_t byte = 0x55U;

    if (BSP_UART_SendAsync(NULL, 1U) != ERR_PARAM) return ERR_FAULT;
    if (BSP_UART_SendAsync(&byte, 0U) != ERR_RANGE) return ERR_FAULT;
    if (BSP_UART_GetStatus(NULL) != ERR_PARAM) return ERR_FAULT;
    return ERR_OK;
}

static int test_queue_and_abort(void)
{
    static const uint8_t k_packet[] = {'U', 'A', 'R', 'T'};
    BSP_UART_Status_t status;
    int ret = BSP_UART_Init();

    if (ret != ERR_OK) return ret;
    ret = BSP_UART_SendAsync(k_packet, sizeof(k_packet));
    if (ret != ERR_OK) return ret;
    ret = BSP_UART_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    if ((!status.initialized) || (status.queued_bytes < sizeof(k_packet))) {
        return ERR_FAULT;
    }
    ret = BSP_UART_Abort();
    if (ret != ERR_OK) return ret;
    ret = BSP_UART_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    if ((status.queued_bytes != 0U) || (status.abort_count == 0U)) {
        return ERR_FAULT;
    }
    return ERR_OK;
}

int Test_UART_RunAll(void)
{
    int ret = test_entry_checks();

    if (ret == ERR_OK) ret = test_queue_and_abort();
    if (ret == ERR_OK) ret = BSP_UART_SelfTest();
    return ret;
}

#endif /* INCLUDE_TESTS */
