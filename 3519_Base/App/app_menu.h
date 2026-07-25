/**
 * @file    app_menu.h
 * @brief   Four-button menu and calibration/diagnostic feature routing
 * @version 1.0
 * @date    2026-07-24
 *
 * @dependency Module (button, line_sensor, attitude, oled)
 * @used_by App (app_runtime)
 */

#ifndef APP_MENU_H
#define APP_MENU_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Initialize menu state at the root page. */
int AppMenu_Init(void);

/** @brief Release menu state. */
int AppMenu_DeInit(void);

/** @brief Verify menu and button dependencies. */
int AppMenu_SelfTest(void);

/**
 * @brief Consume one button event, advance menu state, and refresh OLED.
 * @retval ERR_OK: service completed or OLED is temporarily busy
 * @retval ERR_NOT_INIT: menu is not initialized
 * @retval Other: button, calibration, attitude, or OLED error
 */
int AppMenu_Service(void);

#ifdef INCLUDE_TESTS
/** @brief Override the OLED submit result for deterministic menu tests. */
int AppMenu_TestSetOledResult(int result);

/** @brief Read how many OLED submissions the menu attempted. */
int AppMenu_TestGetOledCallCount(uint32_t *call_count);

/** @brief Read one rendered text line from the menu page buffer. */
int AppMenu_TestGetLine(uint8_t line, const char **text);
#endif

#ifdef __cplusplus
}
#endif

#endif /* APP_MENU_H */
