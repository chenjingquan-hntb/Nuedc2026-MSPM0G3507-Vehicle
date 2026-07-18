/**
 * @file    app_gimbal_vision.c
 * @brief   Gimbal vision snapshot and health integration
 * @version 1.0
 * @date    2026-07-18
 */

#include "app_gimbal_vision.h"

#include <stddef.h>

#include "App/app_health.h"
#include "Config/config_errors.h"
#include "Module/vision_comm.h"

/** @brief Copy the latest communication target into the app snapshot. */
static int update_snapshot(const VisionComm_Status_t *status,
                           AppGimbal_Snapshot_t *snapshot)
{
    VisionComm_Target_t target;
    int ret;

    if ((status == NULL) || (snapshot == NULL)) return ERR_PARAM;
    if (!status->frame_seen) {
        snapshot->target_valid = false;
        return ERR_OK;
    }
    ret = VisionComm_GetTarget(&target);
    if ((ret != ERR_OK) && (ret != ERR_TIMEOUT)) return ret;
    snapshot->vision_error_x_px = target.error_x_px;
    snapshot->vision_error_y_px = target.error_y_px;
    snapshot->vision_sequence = target.sequence;
    snapshot->vision_received_ms = target.received_ms;
    snapshot->vision_source_age_ms = target.source_age_ms;
    snapshot->vision_confidence = target.confidence;
    snapshot->target_valid = target.valid && !status->stale;
    return ERR_OK;
}

/** @brief Service VisionComm and update the app health heartbeat. */
int AppGimbalVision_Service(AppGimbal_Snapshot_t *snapshot,
                            bool *vision_ready)
{
    VisionComm_Status_t status;
    int ret;

    if ((snapshot == NULL) || (vision_ready == NULL)) return ERR_PARAM;
    ret = VisionComm_Service();
    if (ret != ERR_OK) return ret;
    ret = VisionComm_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    *vision_ready = status.online && !status.stale;
    ret = update_snapshot(&status, snapshot);
    if (ret != ERR_OK) return ret;
    /* The camera may boot slower than the MCU. SELF_TEST keeps actuators safe,
     * while this pre-frame heartbeat prevents a watchdog reboot loop. */
    if (!status.frame_seen) {
        return AppHealth_Heartbeat(APP_HEALTH_COMPONENT_VISION);
    }
    if (!(*vision_ready)) return ERR_OK;
    return AppHealth_Heartbeat(APP_HEALTH_COMPONENT_VISION);
}
