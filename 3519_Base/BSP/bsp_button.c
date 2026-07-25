/**
 * @file    bsp_button.c
 * @brief   Raw active-low access for the four menu buttons
 * @version 1.0
 * @date    2026-07-24
 */

#include "bsp_button.h"

#include <stddef.h>

#include "ti_msp_dl_config.h"
#include "Config/config_errors.h"

static bool G_bsp_button_initialized;

static int read_pin(GPIO_Regs *port, uint32_t pin, bool *pressed)
{
    if ((port == NULL) || (pressed == NULL)) return ERR_PARAM;
    *pressed = (DL_GPIO_readPins(port, pin) == 0U);
    return ERR_OK;
}

int BSP_Button_Init(void)
{
    if (G_bsp_button_initialized) return ERR_BUSY;
    G_bsp_button_initialized = true;
    return ERR_OK;
}

int BSP_Button_DeInit(void)
{
    if (!G_bsp_button_initialized) return ERR_NOT_INIT;
    G_bsp_button_initialized = false;
    return ERR_OK;
}

int BSP_Button_SelfTest(void)
{
    bool pressed;
    uint8_t index;
    int ret;

    if (!G_bsp_button_initialized) return ERR_NOT_INIT;
    for (index = 0U; index < (uint8_t)BSP_BUTTON_COUNT; index++) {
        ret = BSP_Button_Read((BSP_Button_Id_t)index, &pressed);
        if (ret != ERR_OK) return ret;
    }
    return ERR_OK;
}

int BSP_Button_Read(BSP_Button_Id_t id, bool *pressed)
{
    if (pressed == NULL) return ERR_PARAM;
    if ((uint32_t)id >= (uint32_t)BSP_BUTTON_COUNT) return ERR_RANGE;
    if (!G_bsp_button_initialized) return ERR_NOT_INIT;

    switch (id) {
        case BSP_BUTTON_UP:
            return read_pin(BUTTON_UP_PORT, BUTTON_UP_UP_PIN, pressed);
        case BSP_BUTTON_DOWN:
            return read_pin(BUTTON_DOWN_PORT, BUTTON_DOWN_DOWN_PIN, pressed);
        case BSP_BUTTON_CONFIRM:
            return read_pin(BUTTON_CONFIRM_PORT, BUTTON_CONFIRM_CONFIRM_PIN,
                            pressed);
        case BSP_BUTTON_BACK:
            return read_pin(BUTTON_BACK_PORT, BUTTON_BACK_BACK_PIN, pressed);
        default:
            return ERR_RANGE;
    }
}
