/**
 * @file    bsp_button.c
 * @brief   四路按键消抖与边沿检测 BSP 实现
 * @version 1.0
 * @date    2026-07-30
 */

#include "bsp_button.h"

#include <stdbool.h>

#include "Config/config_errors.h"
#include "ti_msp_dl_config.h"

#define DEBOUNCE_CYCLES  4U   /**< 5ms×4 = 20ms 消抖窗口 */

typedef struct {
    GPIO_Regs *port;
    uint32_t pin;
} BSP_Button_Pin_t;

static const BSP_Button_Pin_t G_button_pins[BSP_BUTTON_COUNT] = {
    { BUTTON_UP_PORT,    BUTTON_UP_UP_PIN    },
    { BUTTON_DOWN_PORT,  BUTTON_DOWN_DOWN_PIN  },
    { BUTTON_ENTER_PORT, BUTTON_ENTER_ENTER_PIN },
    { BUTTON_EXIT_PORT,  BUTTON_EXIT_EXIT_PIN  },
};

static uint8_t G_button_debounce[BSP_BUTTON_COUNT];
static bool G_button_state[BSP_BUTTON_COUNT];
static bool G_button_event[BSP_BUTTON_COUNT];
static bool G_initialized;

int BSP_Button_Init(void)
{
    uint8_t index;

    if (G_initialized) return ERR_BUSY;

    for (index = 0U; index < BSP_BUTTON_COUNT; index++) {
        G_button_debounce[index] = 0U;
        G_button_state[index] = false;
        G_button_event[index] = false;
    }
    G_initialized = true;
    return ERR_OK;
}

int BSP_Button_Service(void)
{
    uint8_t index;
    bool raw;

    if (!G_initialized) return ERR_NOT_INIT;

    for (index = 0U; index < BSP_BUTTON_COUNT; index++) {
        raw = (DL_GPIO_readPins(G_button_pins[index].port,
                                G_button_pins[index].pin) != 0U);
        if (raw != G_button_state[index]) {
            G_button_debounce[index]++;
            if (G_button_debounce[index] >= DEBOUNCE_CYCLES) {
                /* Press detected: transition from high(1) to low(0) */
                if (!raw && G_button_state[index]) {
                    G_button_event[index] = true;
                }
                G_button_state[index] = raw;
                G_button_debounce[index] = 0U;
            }
        } else {
            G_button_debounce[index] = 0U;
        }
    }
    return ERR_OK;
}

BSP_Button_Event_t BSP_Button_GetEvent(BSP_Button_t button)
{
    if (button >= BSP_BUTTON_COUNT) return BSP_BUTTON_EVENT_NONE;
    if (G_button_event[(uint8_t)button]) {
        G_button_event[(uint8_t)button] = false;
        return BSP_BUTTON_EVENT_PRESS;
    }
    return BSP_BUTTON_EVENT_NONE;
}
