/**
 * @file    test_button.c
 * @brief   Deterministic four-button debounce tests
 */

#ifdef INCLUDE_TESTS

#include "test_button.h"

#include <stdint.h>

#include "BSP/bsp_button.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "Module/button.h"

static int service_samples(uint8_t count)
{
    uint8_t index;
    int ret;

    if (count == 0U) return ERR_RANGE;
    for (index = 0U; index < count; index++) {
        ret = Button_Service();
        if (ret != ERR_OK) return ret;
    }
    return ERR_OK;
}

static int expect_event(Button_Event_t expected)
{
    Button_Event_t event;
    int ret = Button_GetEvent(&event);

    if (ret != ERR_OK) return ret;
    return (event == expected) ? ERR_OK : ERR_FAULT;
}

static int test_debounce_press(void)
{
    const uint8_t k_up_mask = 1U << (uint8_t)BSP_BUTTON_UP;
    int ret = Button_TestSetRawMask(k_up_mask);

    if (ret != ERR_OK) return ret;
    ret = service_samples((uint8_t)(BUTTON_DEBOUNCE_SAMPLES - 1U));
    if (ret != ERR_OK) return ret;
    {
        Button_Event_t event;
        if (Button_GetEvent(&event) != ERR_BUSY) return ERR_FAULT;
    }
    ret = service_samples(1U);
    if (ret != ERR_OK) return ret;
    ret = expect_event(BUTTON_EVENT_UP);
    if (ret != ERR_OK) return ret;
    ret = service_samples((uint8_t)BUTTON_DEBOUNCE_SAMPLES);
    if (ret != ERR_OK) return ret;
    {
        Button_Event_t event;
        return (Button_GetEvent(&event) == ERR_BUSY) ? ERR_OK : ERR_FAULT;
    }
}

static int test_release_and_second_button(void)
{
    const uint8_t k_down_mask = 1U << (uint8_t)BSP_BUTTON_DOWN;
    int ret = Button_TestSetRawMask(0U);

    if (ret != ERR_OK) return ret;
    ret = service_samples((uint8_t)BUTTON_DEBOUNCE_SAMPLES);
    if (ret != ERR_OK) return ret;
    ret = Button_TestSetRawMask(k_down_mask);
    if (ret != ERR_OK) return ret;
    ret = service_samples((uint8_t)BUTTON_DEBOUNCE_SAMPLES);
    if (ret != ERR_OK) return ret;
    return expect_event(BUTTON_EVENT_DOWN);
}

int Test_Button_RunAll(void)
{
    int ret = BSP_Button_Init();

    if (ret != ERR_OK) return ret;
    ret = Button_Init();
    if (ret != ERR_OK) return ret;
    ret = Button_SelfTest();
    if (ret == ERR_OK) ret = test_debounce_press();
    if (ret == ERR_OK) ret = test_release_and_second_button();
    (void)Button_DeInit();
    (void)BSP_Button_DeInit();
    return ret;
}

#endif /* INCLUDE_TESTS */
