/**
 * @file  app_gimbal_vision.h
 * @brief Gimbal vision snapshot and health integration
 */

#ifndef APP_GIMBAL_VISION_H
#define APP_GIMBAL_VISION_H

#include <stdbool.h>

#include "App/app_gimbal_types.h"

int AppGimbalVision_Service(AppGimbal_Snapshot_t *snapshot,
                            bool *vision_ready);

#endif /* APP_GIMBAL_VISION_H */
