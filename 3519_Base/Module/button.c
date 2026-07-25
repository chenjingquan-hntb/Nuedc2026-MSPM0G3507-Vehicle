/**
 * @file    button.c
 * @brief   Debounced press-event module for four menu buttons
 * @version 1.0
 * @date    2026-07-24
 */

#include "button.h"

#include <stdbool.h>
#include <stddef.h>

#include "BSP/bsp_button.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"

static uint8_t G_button_stable_count[BSP_BUTTON_COUNT];
static bool G_button_stable_pressed[BSP_BUTTON_COUNT];
static uint8_t G_button_pending_mask;
static bool G_button_initialized;
#ifdef INCLUDE_TESTS
static bool G_button_test_override;
static uint8_t G_button_test_raw_mask;
#endif

static int read_button(BSP_Button_Id_t id, bool *pressed)
{
    if (pressed == NULL) return ERR_PARAM;
    if ((uint32_t)id >= (uint32_t)BSP_BUTTON_COUNT) return ERR_RANGE;
#ifdef INCLUDE_TESTS
    if (G_button_test_override) {
        *pressed = (G_button_test_raw_mask & (1U << (uint8_t)id)) != 0U;
        return ERR_OK;
    }
#endif
    return BSP_Button_Read(id, pressed);
}

static int update_button(BSP_Button_Id_t id)
{
    bool pressed;
    int ret;

    if ((uint32_t)id >= (uint32_t)BSP_BUTTON_COUNT) return ERR_RANGE;
    ret = read_button(id, &pressed);
    if (ret != ERR_OK) return ret;
    if (pressed == G_button_stable_pressed[id]) {
        G_button_stable_count[id] = 0U;
        return ERR_OK;
    }
    if (G_button_stable_count[id] < BUTTON_DEBOUNCE_SAMPLES) {
        G_button_stable_count[id]++;
    }
    if (G_button_stable_count[id] < BUTTON_DEBOUNCE_SAMPLES) return ERR_OK;
    G_button_stable_count[id] = 0U;
    G_button_stable_pressed[id] = pressed;
    if (pressed) G_button_pending_mask |= (uint8_t)(1U << (uint8_t)id);
    return ERR_OK;
}

int Button_Init(void)
{
    uint8_t index;

    if (G_button_initialized) return ERR_BUSY;
    for (index = 0U; index < (uint8_t)BSP_BUTTON_COUNT; index++) {
        G_button_stable_count[index] = 0U;
        G_button_stable_pressed[index] = false;
    }
    G_button_pending_mask = 0U;
#ifdef INCLUDE_TESTS
    G_button_test_override = false;
    G_button_test_raw_mask = 0U;
#endif
    G_button_initialized = true;
    return ERR_OK;
}

int Button_DeInit(void)
{
    if (!G_button_initialized) return ERR_NOT_INIT;
    G_button_pending_mask = 0U;
    G_button_initialized = false;
    return ERR_OK;
}

int Button_SelfTest(void)
{
    if (!G_button_initialized) return ERR_NOT_INIT;
    return BSP_Button_SelfTest();
}

int Button_Service(void)
{
    uint8_t index;
    int ret;

    if (!G_button_initialized) return ERR_NOT_INIT;
    for (index = 0U; index < (uint8_t)BSP_BUTTON_COUNT; index++) {
        ret = update_button((BSP_Button_Id_t)index);
        if (ret != ERR_OK) return ret;
    }
    return ERR_OK;
}

int Button_GetEvent(Button_Event_t *event)
{
    uint8_t index;

    if (event == NULL) return ERR_PARAM;
    if (!G_button_initialized) return ERR_NOT_INIT;
    if (G_button_pending_mask == 0U) return ERR_BUSY;
    for (index = 0U; index < (uint8_t)BSP_BUTTON_COUNT; index++) {
        if ((G_button_pending_mask & (1U << index)) != 0U) {
            G_button_pending_mask &= (uint8_t)~(1U << index);
            *event = (Button_Event_t)(index + 1U);
            return ERR_OK;
        }
    }
    return ERR_FAULT;
}

#ifdef INCLUDE_TESTS
int Button_TestSetRawMask(uint8_t pressed_mask)
{
    const uint8_t k_valid_mask = (1U << (uint8_t)BSP_BUTTON_COUNT) - 1U;

    if ((pressed_mask & (uint8_t)~k_valid_mask) != 0U) return ERR_RANGE;
    if (!G_button_initialized) return ERR_NOT_INIT;
    G_button_test_raw_mask = pressed_mask;
    G_button_test_override = true;
    return ERR_OK;
}
#endif
