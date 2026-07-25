/**
 * @file    app_status_view.h
 * @brief   OLED page builders for system overview and vehicle diagnostics
 * @version 1.0
 * @date    2026-07-25
 */

#ifndef APP_STATUS_VIEW_H
#define APP_STATUS_VIEW_H

#include "Module/oled.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Build the power-on system status overview page. */
int AppStatusView_BuildOverview(Oled_TextPage_t *page);

/** @brief Build the current full-vehicle diagnostic page. */
int AppStatusView_BuildVehicleTest(Oled_TextPage_t *page);

#ifdef __cplusplus
}
#endif

#endif /* APP_STATUS_VIEW_H */
