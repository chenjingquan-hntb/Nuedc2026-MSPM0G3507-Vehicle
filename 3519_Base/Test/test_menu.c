/**
 * @file    test_menu.c
 * @brief   Deterministic button-to-menu and OLED retry tests
 */

#ifdef INCLUDE_TESTS

#include "test_menu.h"

#include <stdint.h>
#include <string.h>

#include "App/app_menu.h"
#include "BSP/bsp_button.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "Module/button.h"

static int service_button_samples(void)
{
    uint8_t index;
    int ret;

    for (index = 0U; index < BUTTON_DEBOUNCE_SAMPLES; index++) {
        ret = Button_Service();
        if (ret != ERR_OK) return ret;
    }
    return ERR_OK;
}

static int press_button(BSP_Button_Id_t id)
{
    int ret;

    if ((uint32_t)id >= (uint32_t)BSP_BUTTON_COUNT) return ERR_RANGE;
    ret = Button_TestSetRawMask(0U);
    if (ret == ERR_OK) ret = service_button_samples();
    if (ret == ERR_OK) {
        ret = Button_TestSetRawMask((uint8_t)(1U << (uint8_t)id));
    }
    if (ret == ERR_OK) ret = service_button_samples();
    if (ret == ERR_OK) ret = AppMenu_Service();
    return ret;
}

static int expect_oled_calls(uint32_t expected)
{
    uint32_t actual;
    int ret = AppMenu_TestGetOledCallCount(&actual);

    if (ret != ERR_OK) return ret;
    return (actual == expected) ? ERR_OK : ERR_FAULT;
}

static int expect_line(uint8_t line, const char *expected)
{
    const char *actual;
    int ret;

    if (expected == NULL) return ERR_PARAM;
    ret = AppMenu_TestGetLine(line, &actual);
    if (ret != ERR_OK) return ret;
    return (strcmp(actual, expected) == 0) ? ERR_OK : ERR_FAULT;
}

static int test_static_page_refresh(void)
{
    int ret = AppMenu_Service();

    if (ret == ERR_OK) ret = expect_oled_calls(1U);
    if (ret == ERR_OK) ret = expect_line(0U, "MAIN MENU");
    if (ret == ERR_OK) ret = AppMenu_Service();
    if (ret == ERR_OK) ret = expect_oled_calls(2U);
    if (ret == ERR_OK) ret = press_button(BSP_BUTTON_CONFIRM);
    if (ret == ERR_OK) ret = expect_oled_calls(3U);
    if (ret == ERR_OK) ret = expect_line(0U, "MODULE CAL/INIT");
    if (ret == ERR_OK) ret = AppMenu_Service();
    if (ret == ERR_OK) ret = expect_oled_calls(3U);
    if (ret == ERR_OK) ret = press_button(BSP_BUTTON_DOWN);
    if (ret == ERR_OK) ret = expect_oled_calls(4U);
    if (ret == ERR_OK) ret = expect_line(3U, "> IMU ATTITUDE");
    return ret;
}

static int test_busy_retry(void)
{
    int ret = AppMenu_TestSetOledResult(ERR_BUSY);

    if (ret == ERR_OK) ret = press_button(BSP_BUTTON_BACK);
    if (ret == ERR_OK) ret = expect_oled_calls(5U);
    if (ret == ERR_OK) ret = AppMenu_TestSetOledResult(ERR_OK);
    if (ret == ERR_OK) ret = AppMenu_Service();
    if (ret == ERR_OK) ret = expect_oled_calls(6U);
    if (ret == ERR_OK) ret = expect_line(0U, "MAIN MENU");
    if (ret == ERR_OK) ret = AppMenu_Service();
    if (ret == ERR_OK) ret = expect_oled_calls(7U);
    return ret;
}

int Test_Menu_RunAll(void)
{
    int ret = BSP_Button_Init();

    if (ret == ERR_OK) ret = Button_Init();
    if (ret == ERR_OK) ret = AppMenu_Init();
    if (ret == ERR_OK) ret = AppMenu_TestSetOledResult(ERR_OK);
    if (ret == ERR_OK) ret = test_static_page_refresh();
    if (ret == ERR_OK) ret = test_busy_retry();
    (void)AppMenu_DeInit();
    (void)Button_DeInit();
    (void)BSP_Button_DeInit();
    return ret;
}

#endif /* INCLUDE_TESTS */
