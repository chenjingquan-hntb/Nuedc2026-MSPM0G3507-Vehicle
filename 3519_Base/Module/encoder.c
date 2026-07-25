/**
 * @file    encoder.c
 * @brief   Mixed QEI/capture wheel encoder sampling and event module
 * @version 1.0
 * @date    2026-07-23
 */

#include "encoder.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "BSP/bsp_encoder.h"
#include "Config/config_board.h"
#include "Config/config_errors.h"
#include "System/sys_event.h"

#if ((ENCODER_LEFT_DIRECTION_SIGN != 1) &&      (ENCODER_LEFT_DIRECTION_SIGN != -1))
#error "ENCODER_LEFT_DIRECTION_SIGN must be 1 or -1"
#endif

#if ((ENCODER_RIGHT_DIRECTION_SIGN != 1) &&      (ENCODER_RIGHT_DIRECTION_SIGN != -1))
#error "ENCODER_RIGHT_DIRECTION_SIGN must be 1 or -1"
#endif

static Encoder_Data_t G_encoder_data;
static bool G_encoder_module_initialized;

int Encoder_Init(void)
{
    int ret;

    if (G_encoder_module_initialized) return ERR_BUSY;
    ret = BSP_Encoder_Init();
    if (ret != ERR_OK) return ret;
    G_encoder_data = (Encoder_Data_t){0};
    G_encoder_module_initialized = true;
    return ERR_OK;
}

int Encoder_DeInit(void)
{
    int ret;

    if (!G_encoder_module_initialized) return ERR_NOT_INIT;
    ret = BSP_Encoder_DeInit();
    if (ret != ERR_OK) return ret;
    G_encoder_module_initialized = false;
    return ERR_OK;
}

int Encoder_SelfTest(void)
{
    if (!G_encoder_module_initialized) return ERR_NOT_INIT;
    return BSP_Encoder_SelfTest();
}

int Encoder_Service(void)
{
    int16_t left_raw;
    int16_t right_raw;
    int32_t left_delta;
    int32_t right_delta;
    int ret;

    if (!G_encoder_module_initialized) return ERR_NOT_INIT;
    ret = BSP_Encoder_GetDelta(BSP_ENCODER_LEFT, &left_raw);
    if (ret != ERR_OK) return ret;
    ret = BSP_Encoder_GetDelta(BSP_ENCODER_RIGHT, &right_raw);
    if (ret != ERR_OK) return ret;
    left_delta = (int32_t)left_raw * ENCODER_LEFT_DIRECTION_SIGN;
    right_delta = (int32_t)right_raw * ENCODER_RIGHT_DIRECTION_SIGN;
    G_encoder_data.axis[ENCODER_AXIS_LEFT].delta_count = left_delta;
    G_encoder_data.axis[ENCODER_AXIS_LEFT].total_count += left_delta;
    G_encoder_data.axis[ENCODER_AXIS_LEFT].sequence++;
    G_encoder_data.axis[ENCODER_AXIS_RIGHT].delta_count = right_delta;
    G_encoder_data.axis[ENCODER_AXIS_RIGHT].total_count += right_delta;
    G_encoder_data.axis[ENCODER_AXIS_RIGHT].sequence++;
    ret = Event_PublishValue(EVENT_ENCODER_LEFT_UPDATE,
                             (uint32_t)left_delta);
    if (ret != ERR_OK) return ret;
    return Event_PublishValue(EVENT_ENCODER_RIGHT_UPDATE,
                              (uint32_t)right_delta);
}

int Encoder_GetData(Encoder_Data_t *data)
{
    if (data == NULL) return ERR_PARAM;
    if (!G_encoder_module_initialized) return ERR_NOT_INIT;
    *data = G_encoder_data;
    return ERR_OK;
}
