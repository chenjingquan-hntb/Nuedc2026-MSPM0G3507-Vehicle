/**
 * @file    bsp_encoder.h
 * @brief   Left hardware QEI and right capture-decoded encoder access
 * @version 1.1
 * @date    2026-07-24
 */

#ifndef BSP_ENCODER_H
#define BSP_ENCODER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BSP_ENCODER_LEFT = 0,
    BSP_ENCODER_RIGHT,
    BSP_ENCODER_COUNT,
} BSP_Encoder_Channel_t;

/** @brief Initialize the left QEI and right capture decoder state. */
int BSP_Encoder_Init(void);

/** @brief Stop encoder timers and release the encoder BSP state. */
int BSP_Encoder_DeInit(void);

/** @brief Verify that the QEI and capture timers are running. */
int BSP_Encoder_SelfTest(void);

/** @brief Read the current wrapped 16-bit position for one encoder. */
int BSP_Encoder_GetPosition(BSP_Encoder_Channel_t channel,
                            uint16_t *position);

/** @brief Read the signed count change since the previous delta sample. */
int BSP_Encoder_GetDelta(BSP_Encoder_Channel_t channel, int16_t *delta);

/**
 * @brief Decode one pending right-encoder capture edge.
 * @note Called only by the central TIMG7 ISR entry in isr.c.
 */
void BSP_Encoder_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_ENCODER_H */
