/**
 * @file    button.h
 * @brief   Debounced press-event module for four menu buttons
 * @version 1.0
 * @date    2026-07-24
 *
 * @dependency BSP (bsp_button)
 * @used_by App (app_menu)
 *
 * @note Button_Service() must run every BUTTON_SERVICE_PERIOD_MS.
 */

#ifndef BUTTON_H
#define BUTTON_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BUTTON_EVENT_NONE = 0,
    BUTTON_EVENT_UP,
    BUTTON_EVENT_DOWN,
    BUTTON_EVENT_CONFIRM,
    BUTTON_EVENT_BACK,
} Button_Event_t;

/** @brief Initialize debounce state. */
int Button_Init(void);

/** @brief Clear debounce state and pending events. */
int Button_DeInit(void);

/** @brief Verify module and raw GPIO access. */
int Button_SelfTest(void);

/** @brief Sample all four buttons and update debounced press events. */
int Button_Service(void);

/**
 * @brief   Pop the oldest pending press event.
 * @param   event: [out] next event
 * @retval  ERR_OK: event returned
 * @retval  ERR_PARAM: event is NULL
 * @retval  ERR_NOT_INIT: module is not initialized
 * @retval  ERR_BUSY: no press event is pending
 */
int Button_GetEvent(Button_Event_t *event);

#ifdef INCLUDE_TESTS
/** @brief Override raw states with a bit per BSP button for tests. */
int Button_TestSetRawMask(uint8_t pressed_mask);
#endif

#ifdef __cplusplus
}
#endif

#endif /* BUTTON_H */
