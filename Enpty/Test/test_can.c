/**
 * @file  test_can.c
 * @brief On-target CAN BSP boundary tests, excluded from production builds
 */

#ifdef INCLUDE_TESTS

#include <stddef.h>

#include "BSP/bsp_can.h"
#include "Config/config_errors.h"

int Test_CAN_Send_InvalidParam(void)
{
    if (BSP_CAN_SendAsync(NULL) != ERR_PARAM) return ERR_FAULT;
    return ERR_OK;
}

int Test_CAN_Send_InvalidId(void)
{
    const BSP_CAN_Frame_t frame = {.id = 0x0800U, .length = 0U};

    if (BSP_CAN_SendAsync(&frame) != ERR_RANGE) return ERR_FAULT;
    return ERR_OK;
}

int Test_CAN_Send_InvalidLength(void)
{
    const BSP_CAN_Frame_t frame = {.id = 0x0123U, .length = 9U};

    if (BSP_CAN_SendAsync(&frame) != ERR_RANGE) return ERR_FAULT;
    return ERR_OK;
}

int Test_CAN_Receive_InvalidParam(void)
{
    if (BSP_CAN_Receive(NULL) != ERR_PARAM) return ERR_FAULT;
    return ERR_OK;
}

int Test_CAN_Uninitialized(void)
{
    BSP_CAN_Frame_t frame = {0U};

    if (BSP_CAN_SendAsync(&frame) != ERR_NOT_INIT) return ERR_FAULT;
    if (BSP_CAN_Receive(&frame) != ERR_NOT_INIT) return ERR_FAULT;
    return ERR_OK;
}

int Test_CAN_Send_Boundaries(void)
{
    const BSP_CAN_Frame_t frame = {
        .id = BSP_CAN_STANDARD_ID_MAX,
        .length = BSP_CAN_DATA_MAX_LENGTH,
        .data = {0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U},
    };

    return BSP_CAN_SendAsync(&frame);
}

#endif /* INCLUDE_TESTS */
