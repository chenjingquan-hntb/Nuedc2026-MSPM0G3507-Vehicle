/**
 * @file    app_gimbal_target.c
 * @brief   Timestamp-aligned inertial propagation of a vision target ray
 * @version 1.0
 * @date    2026-07-18
 */

#include "app_gimbal_target.h"

#include <math.h>
#include <stddef.h>

#include "Config/config_errors.h"
#include "Config/config_gimbal.h"
#include "Config/config_params.h"
#include "Module/attitude.h"

#define APP_GIMBAL_TARGET_PI          3.14159265358979323846f
#define APP_GIMBAL_TARGET_RAD_TO_DEG  (180.0f / APP_GIMBAL_TARGET_PI)
#define APP_GIMBAL_TARGET_NORM_MIN    0.98f
#define APP_GIMBAL_TARGET_NORM_MAX    1.02f
#define APP_GIMBAL_TARGET_TIME_HALF   0x80000000UL

typedef struct {
    AppGimbal_Calibration_t calibration;
    AppGimbal_TargetEstimate_t estimate;
    AppGimbal_TargetStatus_t status;
    Attitude_Vector_t capture_ray;
    uint32_t capture_timestamp_ms;
    uint32_t received_timestamp_ms;
    uint16_t last_sequence;
    bool sequence_ready;
} AppGimbalTarget_State_t;

static AppGimbalTarget_State_t G_gimbal_target_state;

/** @brief Validate and normalize one calibration without hiding gross errors. */
static int normalize_calibration(AppGimbal_Calibration_t *calibration)
{
    float norm;

    if (calibration == NULL) return ERR_PARAM;
    if (!calibration->valid) return ERR_FAULT;
    if (!isfinite(calibration->focal_length_x_px) ||
        !isfinite(calibration->focal_length_y_px)) return ERR_PARAM;
    if ((calibration->focal_length_x_px <= 1.0f) ||
        (calibration->focal_length_y_px <= 1.0f)) return ERR_RANGE;
    if ((calibration->image_y_sign != 1) &&
        (calibration->image_y_sign != -1)) return ERR_RANGE;
    norm = sqrtf((calibration->body_to_camera.w *
                  calibration->body_to_camera.w) +
                 (calibration->body_to_camera.x *
                  calibration->body_to_camera.x) +
                 (calibration->body_to_camera.y *
                  calibration->body_to_camera.y) +
                 (calibration->body_to_camera.z *
                  calibration->body_to_camera.z));
    if (!isfinite(norm) || (norm < APP_GIMBAL_TARGET_NORM_MIN) ||
        (norm > APP_GIMBAL_TARGET_NORM_MAX)) return ERR_FAULT;
    calibration->body_to_camera.w /= norm;
    calibration->body_to_camera.x /= norm;
    calibration->body_to_camera.y /= norm;
    calibration->body_to_camera.z /= norm;
    return ERR_OK;
}

/** @brief Multiply active rotations using Hamilton convention. */
static int multiply_quaternion(const Attitude_Quaternion_t *left,
                               const Attitude_Quaternion_t *right,
                               Attitude_Quaternion_t *result)
{
    if ((left == NULL) || (right == NULL) || (result == NULL)) {
        return ERR_PARAM;
    }
    result->w = (left->w * right->w) - (left->x * right->x) -
                (left->y * right->y) - (left->z * right->z);
    result->x = (left->w * right->x) + (left->x * right->w) +
                (left->y * right->z) - (left->z * right->y);
    result->y = (left->w * right->y) - (left->x * right->z) +
                (left->y * right->w) + (left->z * right->x);
    result->z = (left->w * right->z) + (left->x * right->y) -
                (left->y * right->x) + (left->z * right->w);
    return ERR_OK;
}

/** @brief Transform one body relative rotation into camera coordinates. */
static int compose_camera_rotation(const Attitude_Quaternion_t *body,
                                   Attitude_Quaternion_t *camera)
{
    Attitude_Quaternion_t inverse;
    Attitude_Quaternion_t intermediate;
    const Attitude_Quaternion_t *mount =
        &G_gimbal_target_state.calibration.body_to_camera;
    int ret;

    if ((body == NULL) || (camera == NULL)) return ERR_PARAM;
    inverse.w = mount->w;
    inverse.x = -mount->x;
    inverse.y = -mount->y;
    inverse.z = -mount->z;
    ret = multiply_quaternion(mount, body, &intermediate);
    if (ret != ERR_OK) return ret;
    return multiply_quaternion(&intermediate, &inverse, camera);
}

/** @brief Rotate a ray by a unit quaternion without allocating matrices. */
static int rotate_ray(const Attitude_Quaternion_t *rotation,
                      const Attitude_Vector_t *source,
                      Attitude_Vector_t *destination)
{
    Attitude_Vector_t cross;
    Attitude_Vector_t second_cross;

    if ((rotation == NULL) || (source == NULL) ||
        (destination == NULL)) return ERR_PARAM;
    cross.x = (rotation->y * source->z) - (rotation->z * source->y);
    cross.y = (rotation->z * source->x) - (rotation->x * source->z);
    cross.z = (rotation->x * source->y) - (rotation->y * source->x);
    second_cross.x = (rotation->y * cross.z) -
                     (rotation->z * cross.y);
    second_cross.y = (rotation->z * cross.x) -
                     (rotation->x * cross.z);
    second_cross.z = (rotation->x * cross.y) -
                     (rotation->y * cross.x);
    destination->x = source->x + (2.0f * rotation->w * cross.x) +
                     (2.0f * second_cross.x);
    destination->y = source->y + (2.0f * rotation->w * cross.y) +
                     (2.0f * second_cross.y);
    destination->z = source->z + (2.0f * rotation->w * cross.z) +
                     (2.0f * second_cross.z);
    return ERR_OK;
}

/** @brief Convert one image-plane error into a normalized camera ray. */
static int build_capture_ray(const AppGimbal_Snapshot_t *snapshot,
                             Attitude_Vector_t *ray)
{
    float norm;

    if ((snapshot == NULL) || (ray == NULL)) return ERR_PARAM;
    ray->x = (float)snapshot->vision_error_x_px /
             G_gimbal_target_state.calibration.focal_length_x_px;
    ray->y = ((float)snapshot->vision_error_y_px *
              (float)G_gimbal_target_state.calibration.image_y_sign) /
             G_gimbal_target_state.calibration.focal_length_y_px;
    ray->z = 1.0f;
    norm = sqrtf((ray->x * ray->x) + (ray->y * ray->y) +
                 (ray->z * ray->z));
    if (!isfinite(norm) || (norm <= 0.0f)) return ERR_FAULT;
    ray->x /= norm;
    ray->y /= norm;
    ray->z /= norm;
    return ERR_OK;
}

/** @brief Reject observations that cannot be aligned to the IMU history. */
static int validate_snapshot(const AppGimbal_Snapshot_t *snapshot)
{
    int32_t received_age_ms;

    if (snapshot == NULL) return ERR_PARAM;
    if (!snapshot->target_valid) return ERR_TIMEOUT;
    if (!snapshot->attitude_ready) return ERR_BUSY;
    if (snapshot->vision_sequence > UINT16_MAX) return ERR_RANGE;
    if (snapshot->vision_confidence < VISION_CONTROL_CONFIDENCE_MIN) {
        return ERR_RANGE;
    }
    if (snapshot->vision_source_age_ms >
        VISION_CONTROL_SOURCE_AGE_MAX_MS) return ERR_RANGE;
    received_age_ms = (int32_t)(snapshot->imu_timestamp_ms -
                                snapshot->vision_received_ms);
    if ((received_age_ms > (int32_t)VISION_FRAME_STALE_TIMEOUT_MS) ||
        (received_age_ms < -(int32_t)GIMBAL_VISION_IMU_SKEW_MAX_MS)) {
        return ERR_TIMING;
    }
    return ERR_OK;
}

/** @brief Enforce one correction per forward uint16 vision sequence. */
static int validate_sequence(uint16_t sequence)
{
    uint16_t delta;

    if (!G_gimbal_target_state.sequence_ready) return ERR_OK;
    delta = (uint16_t)(sequence - G_gimbal_target_state.last_sequence);
    if (delta == 0U) return ERR_BUSY;
    if (delta >= 0x8000U) return ERR_TIMING;
    return ERR_OK;
}

/** @brief Calculate current errors from the stored capture ray. */
static int update_estimate(uint32_t now_ms)
{
    Attitude_Quaternion_t body_rotation;
    Attitude_Quaternion_t camera_rotation;
    Attitude_Vector_t current_ray;
    uint32_t age_ms;
    int ret;

    age_ms = now_ms - G_gimbal_target_state.received_timestamp_ms;
    if ((age_ms >= APP_GIMBAL_TARGET_TIME_HALF) ||
        (age_ms > VISION_FRAME_STALE_TIMEOUT_MS)) return ERR_TIMEOUT;
    ret = Attitude_GetRelativeRotation(
        G_gimbal_target_state.capture_timestamp_ms, now_ms, &body_rotation);
    if (ret != ERR_OK) return ret;
    ret = compose_camera_rotation(&body_rotation, &camera_rotation);
    if (ret != ERR_OK) return ret;
    ret = rotate_ray(&camera_rotation, &G_gimbal_target_state.capture_ray,
                     &current_ray);
    if (ret != ERR_OK) return ret;
    if (!isfinite(current_ray.x) || !isfinite(current_ray.y) ||
        !isfinite(current_ray.z) ||
        (current_ray.z < GIMBAL_TARGET_RAY_Z_MIN)) return ERR_FAULT;
    G_gimbal_target_state.estimate.yaw_error_deg =
        atan2f(current_ray.x, current_ray.z) * APP_GIMBAL_TARGET_RAD_TO_DEG;
    G_gimbal_target_state.estimate.pitch_error_deg =
        atan2f(current_ray.y, current_ray.z) * APP_GIMBAL_TARGET_RAD_TO_DEG;
    G_gimbal_target_state.estimate.corrected_timestamp_ms = now_ms;
    G_gimbal_target_state.estimate.delay_compensated =
        now_ms != G_gimbal_target_state.capture_timestamp_ms;
    G_gimbal_target_state.estimate.valid = true;
    return ERR_OK;
}

int AppGimbalTarget_Init(void)
{
    int ret;

    if (G_gimbal_target_state.status.initialized) return ERR_BUSY;
    G_gimbal_target_state = (AppGimbalTarget_State_t){0};
    G_gimbal_target_state.calibration.body_to_camera =
        (Attitude_Quaternion_t){GIMBAL_BODY_TO_CAMERA_Q_W,
            GIMBAL_BODY_TO_CAMERA_Q_X, GIMBAL_BODY_TO_CAMERA_Q_Y,
            GIMBAL_BODY_TO_CAMERA_Q_Z};
    G_gimbal_target_state.calibration.focal_length_x_px =
        GIMBAL_CAMERA_FOCAL_LENGTH_X_PX;
    G_gimbal_target_state.calibration.focal_length_y_px =
        GIMBAL_CAMERA_FOCAL_LENGTH_Y_PX;
    G_gimbal_target_state.calibration.image_y_sign =
        GIMBAL_CAMERA_IMAGE_Y_SIGN;
    G_gimbal_target_state.calibration.valid =
        GIMBAL_CALIBRATION_VALID != 0U;
    G_gimbal_target_state.status.initialized = true;
    ret = normalize_calibration(&G_gimbal_target_state.calibration);
    G_gimbal_target_state.status.calibration_valid = ret == ERR_OK;
    return ERR_OK;
}

int AppGimbalTarget_DeInit(void)
{
    if (!G_gimbal_target_state.status.initialized) return ERR_NOT_INIT;
    G_gimbal_target_state = (AppGimbalTarget_State_t){0};
    return ERR_OK;
}

int AppGimbalTarget_SelfTest(void)
{
    if (!G_gimbal_target_state.status.initialized) return ERR_NOT_INIT;
    return G_gimbal_target_state.status.calibration_valid ? ERR_OK : ERR_FAULT;
}

int AppGimbalTarget_UpdateVision(const AppGimbal_Snapshot_t *snapshot)
{
    uint16_t sequence;
    int ret;

    if (snapshot == NULL) return ERR_PARAM;
    if (!G_gimbal_target_state.status.initialized) return ERR_NOT_INIT;
    if (!G_gimbal_target_state.status.calibration_valid) return ERR_FAULT;
    ret = validate_snapshot(snapshot);
    if (ret != ERR_OK) {
        G_gimbal_target_state.estimate.valid = false;
        G_gimbal_target_state.status.rejected_vision_count++;
        if (!snapshot->target_valid) {
            G_gimbal_target_state.status.source_ready = false;
            G_gimbal_target_state.sequence_ready = false;
        }
        return ret;
    }
    sequence = (uint16_t)snapshot->vision_sequence;
    ret = validate_sequence(sequence);
    if (ret == ERR_BUSY) {
        G_gimbal_target_state.status.duplicate_vision_count++;
        return ret;
    }
    if (ret != ERR_OK) {
        G_gimbal_target_state.status.rejected_vision_count++;
        return ret;
    }
    ret = build_capture_ray(snapshot, &G_gimbal_target_state.capture_ray);
    if (ret != ERR_OK) return ret;
    G_gimbal_target_state.capture_timestamp_ms =
        snapshot->vision_received_ms - snapshot->vision_source_age_ms;
    G_gimbal_target_state.received_timestamp_ms =
        snapshot->vision_received_ms;
    G_gimbal_target_state.last_sequence = sequence;
    G_gimbal_target_state.sequence_ready = true;
    G_gimbal_target_state.status.source_ready = true;
    G_gimbal_target_state.estimate.source_sequence = sequence;
    G_gimbal_target_state.estimate.source_age_ms =
        snapshot->vision_source_age_ms;
    ret = update_estimate(snapshot->imu_timestamp_ms);
    if (ret != ERR_OK) {
        G_gimbal_target_state.estimate.valid = false;
        G_gimbal_target_state.status.delay_compensation_miss_count++;
        return ret;
    }
    G_gimbal_target_state.status.accepted_vision_count++;
    return ERR_OK;
}

int AppGimbalTarget_Propagate(uint32_t now_ms)
{
    int ret;

    if (!G_gimbal_target_state.status.initialized) return ERR_NOT_INIT;
    if (!G_gimbal_target_state.status.calibration_valid) return ERR_FAULT;
    if (!G_gimbal_target_state.status.source_ready) return ERR_BUSY;
    ret = update_estimate(now_ms);
    if (ret != ERR_OK) G_gimbal_target_state.estimate.valid = false;
    return ret;
}

int AppGimbalTarget_GetEstimate(AppGimbal_TargetEstimate_t *estimate)
{
    if (estimate == NULL) return ERR_PARAM;
    if (!G_gimbal_target_state.status.initialized) return ERR_NOT_INIT;
    *estimate = G_gimbal_target_state.estimate;
    return G_gimbal_target_state.status.source_ready ? ERR_OK : ERR_BUSY;
}

int AppGimbalTarget_GetStatus(AppGimbal_TargetStatus_t *status)
{
    if (status == NULL) return ERR_PARAM;
    if (!G_gimbal_target_state.status.initialized) return ERR_NOT_INIT;
    *status = G_gimbal_target_state.status;
    return ERR_OK;
}

#ifdef INCLUDE_TESTS
int AppGimbalTarget_TestSetCalibration(
    const AppGimbal_Calibration_t *calibration)
{
    AppGimbal_Calibration_t candidate;
    int ret;

    if (calibration == NULL) return ERR_PARAM;
    if (!G_gimbal_target_state.status.initialized) return ERR_NOT_INIT;
    candidate = *calibration;
    ret = normalize_calibration(&candidate);
    if (ret != ERR_OK) return ret;
    G_gimbal_target_state.calibration = candidate;
    G_gimbal_target_state.status.calibration_valid = true;
    G_gimbal_target_state.status.source_ready = false;
    G_gimbal_target_state.sequence_ready = false;
    G_gimbal_target_state.estimate = (AppGimbal_TargetEstimate_t){0};
    return ERR_OK;
}
#endif
