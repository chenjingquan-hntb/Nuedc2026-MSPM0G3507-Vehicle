/**
 * @file    bsp_encoder.c
 * @brief   Left hardware QEI and right capture-decoded encoder driver
 * @version 1.1
 * @date    2026-07-24
 */

#include "bsp_encoder.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ti_msp_dl_config.h"
#include "Config/config_board.h"
#include "Config/config_errors.h"

#define BSP_ENCODER_COUNTER_MODULUS 65536L
#define BSP_ENCODER_POSITIVE_LIMIT  0x7FFFU
#define BSP_ENCODER_STATE_MASK      0x03U
#define BSP_ENCODER_STATE_SHIFT     2U
#define BSP_ENCODER_CAPTURE_INTERRUPTS \
    (DL_TIMERG_INTERRUPT_CC0_DN_EVENT | DL_TIMERG_INTERRUPT_CC1_DN_EVENT)

static const int8_t k_quadrature_delta[16] = {
     0,  1, -1,  0,
    -1,  0,  0,  1,
     1,  0,  0, -1,
     0, -1,  1,  0,
};

static volatile uint16_t G_encoder_right_position;
static uint16_t G_encoder_previous[BSP_ENCODER_COUNT];
static uint8_t G_encoder_right_state;
static volatile bool G_encoder_initialized;

static int read_right_state(uint8_t *state)
{
    uint8_t phase_a;
    uint8_t phase_b;

    if (state == NULL) return ERR_PARAM;
    phase_a = (DL_GPIO_readPins(ENCODER_RIGHT_A_PORT,
                               ENCODER_RIGHT_A_PIN) != 0U) ? 1U : 0U;
    phase_b = (DL_GPIO_readPins(ENCODER_RIGHT_B_PORT,
                               ENCODER_RIGHT_B_PIN) != 0U) ? 1U : 0U;
    *state = (uint8_t)((phase_a << 1U) | phase_b);
    return ERR_OK;
}

static int read_position(BSP_Encoder_Channel_t channel, uint16_t *position)
{
    if (position == NULL) return ERR_PARAM;
    if (channel >= BSP_ENCODER_COUNT) return ERR_RANGE;
    if (channel == BSP_ENCODER_LEFT) {
        *position = (uint16_t)DL_TimerG_getTimerCount(
            QEI_LEFT_ENCODER_PERIPH);
    } else {
        *position = G_encoder_right_position;
    }
    return ERR_OK;
}

int BSP_Encoder_Init(void)
{
    uint8_t right_state;
    int ret;

    if (G_encoder_initialized) return ERR_BUSY;
    NVIC_DisableIRQ(ENCODER_RIGHT_CAPTURE_IRQN);
    DL_TimerG_stopCounter(ENCODER_RIGHT_CAPTURE_PERIPH);
    DL_TimerG_clearInterruptStatus(ENCODER_RIGHT_CAPTURE_PERIPH,
                                   BSP_ENCODER_CAPTURE_INTERRUPTS);
    NVIC_ClearPendingIRQ(ENCODER_RIGHT_CAPTURE_IRQN);
    ret = read_right_state(&right_state);
    if (ret != ERR_OK) return ret;
    if (!DL_TimerG_isRunning(QEI_LEFT_ENCODER_PERIPH)) {
        DL_TimerG_startCounter(QEI_LEFT_ENCODER_PERIPH);
    }
    G_encoder_right_position = 0U;
    G_encoder_right_state = right_state;
    G_encoder_previous[BSP_ENCODER_LEFT] =
        (uint16_t)DL_TimerG_getTimerCount(QEI_LEFT_ENCODER_PERIPH);
    G_encoder_previous[BSP_ENCODER_RIGHT] = 0U;
    DL_TimerG_startCounter(ENCODER_RIGHT_CAPTURE_PERIPH);
    G_encoder_initialized = true;
    NVIC_EnableIRQ(ENCODER_RIGHT_CAPTURE_IRQN);
    return ERR_OK;
}

int BSP_Encoder_DeInit(void)
{
    if (!G_encoder_initialized) return ERR_NOT_INIT;
    NVIC_DisableIRQ(ENCODER_RIGHT_CAPTURE_IRQN);
    G_encoder_initialized = false;
    DL_TimerG_stopCounter(QEI_LEFT_ENCODER_PERIPH);
    DL_TimerG_stopCounter(ENCODER_RIGHT_CAPTURE_PERIPH);
    DL_TimerG_clearInterruptStatus(ENCODER_RIGHT_CAPTURE_PERIPH,
                                   BSP_ENCODER_CAPTURE_INTERRUPTS);
    NVIC_ClearPendingIRQ(ENCODER_RIGHT_CAPTURE_IRQN);
    return ERR_OK;
}

int BSP_Encoder_SelfTest(void)
{
    if (!G_encoder_initialized) return ERR_NOT_INIT;
    if (!DL_TimerG_isRunning(QEI_LEFT_ENCODER_PERIPH) ||
        !DL_TimerG_isRunning(ENCODER_RIGHT_CAPTURE_PERIPH)) {
        return ERR_FAULT;
    }
    return ERR_OK;
}

int BSP_Encoder_GetPosition(BSP_Encoder_Channel_t channel,
                            uint16_t *position)
{
    if (position == NULL) return ERR_PARAM;
    if (channel >= BSP_ENCODER_COUNT) return ERR_RANGE;
    if (!G_encoder_initialized) return ERR_NOT_INIT;
    return read_position(channel, position);
}

int BSP_Encoder_GetDelta(BSP_Encoder_Channel_t channel, int16_t *delta)
{
    uint16_t position;
    uint16_t wrapped_delta;
    int ret;

    if (delta == NULL) return ERR_PARAM;
    if (channel >= BSP_ENCODER_COUNT) return ERR_RANGE;
    if (!G_encoder_initialized) return ERR_NOT_INIT;
    ret = read_position(channel, &position);
    if (ret != ERR_OK) return ret;
    wrapped_delta = (uint16_t)(position - G_encoder_previous[channel]);
    if (wrapped_delta <= BSP_ENCODER_POSITIVE_LIMIT) {
        *delta = (int16_t)wrapped_delta;
    } else {
        *delta = (int16_t)((int32_t)wrapped_delta -
                           BSP_ENCODER_COUNTER_MODULUS);
    }
    G_encoder_previous[channel] = position;
    return ERR_OK;
}

void BSP_Encoder_IRQHandler(void)
{
    DL_TIMER_IIDX interrupt_index;
    uint8_t current_state;
    uint8_t transition_index;
    int ret;

    interrupt_index = DL_TimerG_getPendingInterrupt(
        ENCODER_RIGHT_CAPTURE_PERIPH);
    if ((interrupt_index != DL_TIMER_IIDX_CC0_DN) &&
        (interrupt_index != DL_TIMER_IIDX_CC1_DN)) return;
    if (!G_encoder_initialized) return;
    ret = read_right_state(&current_state);
    if (ret != ERR_OK) return;
    transition_index = (uint8_t)(
        ((G_encoder_right_state & BSP_ENCODER_STATE_MASK) <<
         BSP_ENCODER_STATE_SHIFT) |
        (current_state & BSP_ENCODER_STATE_MASK));
    G_encoder_right_position = (uint16_t)(G_encoder_right_position +
        k_quadrature_delta[transition_index]);
    G_encoder_right_state = current_state;
}
