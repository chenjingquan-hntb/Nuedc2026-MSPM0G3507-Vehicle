/**
 * @file    bsp_i2c.h
 * @brief   Non-blocking I2C controller abstraction for OLED transfers
 * @version 1.0
 * @date    2026-07-13
 *
 * @dependency HAL (DL_I2C, NVIC)
 * @used_by Module (oled)
 * @hardware I2C1 on PB2 (SCL) and PB3 (SDA)
 *
 * @note    Transfer buffers must remain valid until completion.
 * @warning Call BSP_I2C_GetResult() before reusing a transfer buffer.
 */

#ifndef BSP_I2C_H
#define BSP_I2C_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BSP_I2C_OWNER_OLED = 0,
    BSP_I2C_OWNER_COUNT,
} BSP_I2C_Owner_t;

/**
 * @brief   Initialize the I2C BSP state and controller interrupt.
 * @retval  ERR_OK: initialized
 * @retval  ERR_BUSY: already initialized
 */
int BSP_I2C_Init(void);

/**
 * @brief   Abort an active transfer and disable the I2C controller.
 * @retval  ERR_OK: deinitialized
 * @retval  ERR_NOT_INIT: BSP was not initialized
 */
int BSP_I2C_DeInit(void);

/**
 * @brief   Verify controller state without accessing an I2C target.
 * @retval  ERR_OK: controller is enabled and idle
 * @retval  ERR_NOT_INIT: BSP was not initialized
 * @retval  ERR_BUSY: controller or bus is busy
 * @retval  ERR_FAULT: controller reports an error
 */
int BSP_I2C_SelfTest(void);

/**
 * @brief   Start an interrupt-driven controller write.
 * @param   address: 7-bit target address
 * @param   data: stable transmit buffer
 * @param   length: transfer length in bytes, 1 to 4095
 * @retval  ERR_OK: transfer started
 * @retval  ERR_PARAM: data is NULL
 * @retval  ERR_RANGE: address or length is invalid
 * @retval  ERR_NOT_INIT: BSP was not initialized
 * @retval  ERR_BUSY: another transfer or bus activity is present
 * @retval  ERR_FAULT: controller reports an error
 */
int BSP_I2C_WriteAsync(BSP_I2C_Owner_t owner, uint8_t address,
                       const uint8_t *data, uint16_t length,
                       uint16_t timeout_ms);

/**
 * @brief   Consume the current asynchronous transfer result.
 * @retval  ERR_OK: idle or transfer completed successfully
 * @retval  ERR_BUSY: transfer is still active
 * @retval  ERR_NOT_INIT: BSP was not initialized
 * @retval  ERR_NACK: target did not acknowledge
 * @retval  ERR_FAULT: arbitration or controller fault
 */
int BSP_I2C_GetResult(BSP_I2C_Owner_t owner);

/**
 * @brief   Abort and clear the current transfer state.
 * @retval  ERR_OK: transfer state cleared
 * @retval  ERR_NOT_INIT: BSP was not initialized
 */
int BSP_I2C_Abort(BSP_I2C_Owner_t owner);

/**
 * @brief   Handle the OLED I2C interrupt.
 * @note    Called only by the ISR entry in isr.c.
 */
void BSP_I2C_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_I2C_H */
