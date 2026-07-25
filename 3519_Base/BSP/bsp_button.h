/**
 * @file    bsp_button.h
 * @brief   Raw active-low access for the four menu buttons
 * @version 1.0
 * @date    2026-07-24
 *
 * @dependency SysConfig generated GPIO definitions
 * @used_by Module (button)
 */

#ifndef BSP_BUTTON_H
#define BSP_BUTTON_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BSP_BUTTON_UP = 0,
    BSP_BUTTON_DOWN,
    BSP_BUTTON_CONFIRM,
    BSP_BUTTON_BACK,
    BSP_BUTTON_COUNT,
} BSP_Button_Id_t;

/** @brief Claim the SysConfig-initialized button inputs. */
int BSP_Button_Init(void);

/** @brief Release the logical button BSP state. */
int BSP_Button_DeInit(void);

/** @brief Verify all four generated GPIO mappings are readable. */
int BSP_Button_SelfTest(void);

/**
 * @brief   Read one active-low button.
 * @param   id: logical button identifier
 * @param   pressed: [out] true when the pin is pulled low
 * @retval  ERR_OK: state returned
 * @retval  ERR_PARAM: pressed is NULL
 * @retval  ERR_RANGE: id is invalid
 * @retval  ERR_NOT_INIT: BSP is not initialized
 */
int BSP_Button_Read(BSP_Button_Id_t id, bool *pressed);

#ifdef __cplusplus
}
#endif

#endif /* BSP_BUTTON_H */
