/**
 * @file    bsp_tb6612.h
 * @brief   Dual-channel TB6612 brushed-motor driver abstraction
 * @version 1.1
 * @date    2026-07-24
 */

#ifndef BSP_TB6612_H
#define BSP_TB6612_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_TB6612_DUTY_MAX_PERMYRIAD 10000

typedef enum {
    BSP_TB6612_CHANNEL_LEFT = 0,
    BSP_TB6612_CHANNEL_RIGHT,
    BSP_TB6612_CHANNEL_COUNT,
} BSP_Tb6612_Channel_t;

typedef enum {
    BSP_TB6612_STOP_COAST = 0,
    BSP_TB6612_STOP_BRAKE,
} BSP_Tb6612_StopMode_t;

typedef struct {
    int16_t duty_permyriad[BSP_TB6612_CHANNEL_COUNT];
    BSP_Tb6612_StopMode_t stop_mode;
    bool standby_enabled;
    bool initialized;
} BSP_Tb6612_Status_t;

/** @brief Initialize TB6612 outputs in coast mode with STBY disabled. */
int BSP_Tb6612_Init(void);

/** @brief Force safe outputs and release the TB6612 BSP state. */
int BSP_Tb6612_DeInit(void);

/** @brief Verify configured PWM/GPIO state and BSP availability. */
int BSP_Tb6612_SelfTest(void);

/**
 * @brief Set one logical motor output.
 * @param channel Logical left or right motor channel.
 * @param duty_permyriad Signed duty in [-10000, 10000].
 * @retval ERR_OK Output accepted.
 * @retval ERR_RANGE Channel or duty is outside its valid range.
 * @retval ERR_NOT_INIT Driver has not been initialized.
 * @note Zero duty selects coast mode for the requested channel.
 */
int BSP_Tb6612_SetOutput(BSP_Tb6612_Channel_t channel,
                         int16_t duty_permyriad);

/**
 * @brief Enable or disable the TB6612 STBY input.
 * @param enabled True releases standby; false first forces coast outputs.
 * @retval ERR_OK State changed safely.
 * @retval ERR_NOT_INIT Driver has not been initialized.
 * @note INCLUDE_TESTS keeps the physical STBY pin low.
 */
int BSP_Tb6612_SetStandby(bool enabled);

/**
 * @brief Stop both bridges using coast or short-brake input states.
 * @param stop_mode Requested stop behavior.
 * @retval ERR_OK Both PWM outputs are zero and direction inputs are safe.
 */
int BSP_Tb6612_Stop(BSP_Tb6612_StopMode_t stop_mode);

/** @brief Copy the latest logical TB6612 output state. */
int BSP_Tb6612_GetStatus(BSP_Tb6612_Status_t *status);

#ifdef __cplusplus
}
#endif

#endif /* BSP_TB6612_H */
