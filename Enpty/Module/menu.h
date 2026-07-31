/**
 * @file    menu.h
 * @brief   Four-button menu, parameter editing, and Q1 control entry points.
 * @version 1.1
 * @date    2026-07-30
 */

#ifndef MENU_H
#define MENU_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MENU_PARAM_BASE_SPEED = 0,
    MENU_PARAM_POS_KP,
    MENU_PARAM_POS_KD,
    MENU_PARAM_SPD_KP,
    MENU_PARAM_SPD_KD,
    MENU_PARAM_SPD_KI,
    MENU_PARAM_STARTUP_DELAY,
    MENU_PARAM_FINISH_ACTIVE,
    MENU_PARAM_FINISH_HOLD,
    MENU_PARAM_EMA_ALPHA,
    MENU_PARAM_RESERVED_10, /* Keep persisted slot 10 for compatibility. */
    MENU_PARAM_COUNT
} Menu_ParamId_t;

typedef struct {
    const char *name;
    int16_t default_val;
    int16_t min_val;
    int16_t max_val;
    int16_t step;
    uint8_t decimals;
} Menu_ParamDef_t;

/** Initialize menu state, defaults, and persisted parameters. */
int Menu_Init(void);

/**
 * Process one menu input/render cycle. When inactive, ENTER opens the root
 * menu; the root-level Exit Menu action releases the OLED to the status view.
 */
int Menu_Service(void);

/** Read the current runtime value of one tunable parameter. */
int16_t Menu_GetParam(Menu_ParamId_t id);

/** Return the immutable parameter definition table. */
const Menu_ParamDef_t *Menu_GetParamDefs(void);

/** Return true while the menu owns the OLED display. */
bool Menu_OwnsDisplay(void);

/** Persist all current tunable parameters. */
int Menu_SaveParams(void);

/** Load persisted parameters, leaving defaults in place when unavailable. */
int Menu_LoadParams(void);

#ifdef __cplusplus
}
#endif

#endif /* MENU_H */
