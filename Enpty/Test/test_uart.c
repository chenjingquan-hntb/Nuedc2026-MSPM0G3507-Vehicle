/**
 * @file  test_uart.c
 * @brief UART DMA transport boundary tests
 */

#ifdef INCLUDE_TESTS

#include "test_uart.h"

#include <stddef.h>

#include "BSP/bsp_uart.h"
#include "BSP/bsp_maixcam_uart.h"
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

/** @brief Verify MaixCAM variable-length RX ring and abort recovery. */
static int test_maixcam_stream(void)
{
    static const uint8_t k_stream[] = {
        0xA5U, 0x5AU, 0x01U, 0x00U, 0x11U, 0x22U, 0x33U, 0x44U,
    };
    BSP_MaixcamUART_Status_t status;
    uint8_t output[5U];
    uint16_t length;
    int ret = BSP_MaixcamUART_Init();

    if (ret != ERR_OK) return ret;
    if (BSP_MaixcamUART_ReadAvailable(NULL, 1U, &length) != ERR_PARAM) {
        return ERR_FAULT;
    }
    ret = BSP_MaixcamUART_TestInjectRx(k_stream, sizeof(k_stream));
    if (ret != ERR_OK) return ret;
    ret = BSP_MaixcamUART_ReadAvailable(output, sizeof(output), &length);
    if (ret != ERR_OK) return ret;
    if ((length != sizeof(output)) || (output[0U] != 0xA5U)) {
        return ERR_FAULT;
    }
    ret = BSP_MaixcamUART_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    if (status.available_bytes != 3U) return ERR_FAULT;
    ret = BSP_MaixcamUART_Abort();
    if (ret != ERR_OK) return ret;
    ret = BSP_MaixcamUART_SelfTest();
    (void)BSP_MaixcamUART_DeInit();
    return ret;
}

/** @brief Verify ring wrap, full detection, and preserved byte order. */
static int test_maixcam_ring_wrap(void)
{
    uint8_t input[BSP_MAIXCAM_UART_RX_RING_SIZE];
    uint8_t output[96U];
    uint16_t length;
    uint16_t index;
    int ret = BSP_MaixcamUART_Init();

    if (ret != ERR_OK) return ret;
    for (index = 0U; index < sizeof(input); index++) input[index] = (uint8_t)index;
    ret = BSP_MaixcamUART_TestInjectRx(input, sizeof(input));
    if (ret != ERR_OK) return ret;
    if (BSP_MaixcamUART_TestInjectRx(input, 1U) != ERR_BUSY) return ERR_FAULT;
    ret = BSP_MaixcamUART_ReadAvailable(output, sizeof(output), &length);
    if ((ret != ERR_OK) || (length != sizeof(output))) return ERR_FAULT;
    for (index = 0U; index < length; index++) {
        if (output[index] != (uint8_t)index) return ERR_FAULT;
    }
    ret = BSP_MaixcamUART_TestInjectRx(input, 64U);
    if (ret != ERR_OK) return ret;
    (void)BSP_MaixcamUART_Abort();
    return BSP_MaixcamUART_DeInit();
}

/** @brief Verify line-error diagnostics trigger bounded RX recovery. */
static int test_maixcam_fault_recovery(void)
{
    BSP_MaixcamUART_Status_t status;
    uint8_t faults = BSP_MAIXCAM_UART_FAULT_OVERRUN |
        BSP_MAIXCAM_UART_FAULT_FRAMING;
    int ret = BSP_MaixcamUART_Init();

    if (ret != ERR_OK) return ret;
    ret = BSP_MaixcamUART_TestSignalRxFault(faults);
    if (ret != ERR_OK) return ret;
    ret = BSP_MaixcamUART_Service();
    if (ret != ERR_OK) return ret;
    ret = BSP_MaixcamUART_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    if ((status.uart_overrun_errors != 1U) ||
        (status.uart_framing_errors != 1U) ||
        (status.rx_recovery_count != 1U) || !status.rx_dma_armed) {
        return ERR_FAULT;
    }
    return BSP_MaixcamUART_DeInit();
}

int Test_UART_RunAll(void)
{
    int ret = test_entry_checks();

    if (ret == ERR_OK) ret = test_queue_and_abort();
    if (ret == ERR_OK) ret = test_maixcam_stream();
    if (ret == ERR_OK) ret = test_maixcam_ring_wrap();
    if (ret == ERR_OK) ret = test_maixcam_fault_recovery();
    if (ret == ERR_OK) ret = BSP_UART_SelfTest();
    return ret;
}

#endif /* INCLUDE_TESTS */
