/**
 * @file    attitude_history.c
 * @brief   Internal gyro-only cumulative rotation history
 * @version 1.0
 * @date    2026-07-18
 */

#include "attitude_history.h"

#include <math.h>
#include <stdbool.h>
#include <stddef.h>

#include "attitude_math.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"

#define ATTITUDE_HISTORY_DEG_TO_RAD 0.01745329251994329577f
#define ATTITUDE_HISTORY_HALF_RANGE 0x80000000UL
#define ATTITUDE_HISTORY_UNIT_NORM_MIN 0.99f
#define ATTITUDE_HISTORY_UNIT_NORM_MAX 1.01f
#define ATTITUDE_HISTORY_TIMESTAMP_TOLERANCE_MS 1.1f
#define ATTITUDE_HISTORY_TIME_AFTER(left, right) \
    (((left) != (right)) && \
     (((uint32_t)((left) - (right))) < ATTITUDE_HISTORY_HALF_RANGE))

typedef struct {
    uint32_t timestamp_ms;
    Attitude_Quaternion_t cumulative_rotation;
} AttitudeHistory_Entry_t;

typedef struct {
    AttitudeHistory_Entry_t entries[ATTITUDE_HISTORY_CAPACITY];
    Attitude_Quaternion_t cumulative_rotation;
    Attitude_Vector_t last_angular_rate_dps;
    uint32_t last_timestamp_ms;
    uint32_t last_sequence;
    uint32_t discontinuity_timestamp_ms;
    uint8_t write_index;
    uint8_t count;
    bool initialized;
    bool baseline_ready;
    bool has_discontinuity;
} AttitudeHistory_State_t;

static AttitudeHistory_State_t G_attitude_history_state;

/** @brief Reject corrupted history before normalization can hide it. */
static int validate_unit_quaternion(const Attitude_Quaternion_t *quaternion)
{
    float norm;

    if (quaternion == NULL) return ERR_PARAM;
    norm = sqrtf((quaternion->w * quaternion->w) +
                 (quaternion->x * quaternion->x) +
                 (quaternion->y * quaternion->y) +
                 (quaternion->z * quaternion->z));
    if (!isfinite(norm) || (norm < ATTITUDE_HISTORY_UNIT_NORM_MIN) ||
        (norm > ATTITUDE_HISTORY_UNIT_NORM_MAX)) return ERR_FAULT;
    return ERR_OK;
}

/** @brief Return a chronological ring entry. */
static int get_entry(uint8_t order, const AttitudeHistory_Entry_t **entry)
{
    uint8_t oldest_index;
    uint8_t entry_index;

    if (entry == NULL) return ERR_PARAM;
    if (order >= G_attitude_history_state.count) return ERR_RANGE;
    oldest_index = (uint8_t)((G_attitude_history_state.write_index +
        ATTITUDE_HISTORY_CAPACITY - G_attitude_history_state.count) %
        ATTITUDE_HISTORY_CAPACITY);
    entry_index = (uint8_t)((oldest_index + order) %
                             ATTITUDE_HISTORY_CAPACITY);
    *entry = &G_attitude_history_state.entries[entry_index];
    return ERR_OK;
}

/** @brief Append the current cumulative rotation to the ring. */
static int append_entry(uint32_t timestamp_ms)
{
    AttitudeHistory_Entry_t *entry =
        &G_attitude_history_state.entries[G_attitude_history_state.write_index];

    entry->timestamp_ms = timestamp_ms;
    entry->cumulative_rotation = G_attitude_history_state.cumulative_rotation;
    G_attitude_history_state.write_index = (uint8_t)(
        (G_attitude_history_state.write_index + 1U) % ATTITUDE_HISTORY_CAPACITY);
    if (G_attitude_history_state.count < ATTITUDE_HISTORY_CAPACITY) {
        G_attitude_history_state.count++;
    }
    return ERR_OK;
}

/** @brief Multiply two active rotation quaternions. */
static int multiply_quaternion(const Attitude_Quaternion_t *left,
                               const Attitude_Quaternion_t *right,
                               Attitude_Quaternion_t *result)
{
    int ret;

    if ((left == NULL) || (right == NULL) || (result == NULL)) return ERR_PARAM;
    ret = validate_unit_quaternion(left);
    if (ret != ERR_OK) return ret;
    ret = validate_unit_quaternion(right);
    if (ret != ERR_OK) return ret;
    result->w = (left->w * right->w) - (left->x * right->x) -
                (left->y * right->y) - (left->z * right->z);
    result->x = (left->w * right->x) + (left->x * right->w) +
                (left->y * right->z) - (left->z * right->y);
    result->y = (left->w * right->y) - (left->x * right->z) +
                (left->y * right->w) + (left->z * right->x);
    result->z = (left->w * right->z) + (left->x * right->y) -
                (left->y * right->x) + (left->z * right->w);
    return AttitudeMath_NormalizeQuaternion(result);
}

/** @brief Interpolate unit quaternions on the same hemisphere. */
static int interpolate_quaternion(const Attitude_Quaternion_t *left,
                                  const Attitude_Quaternion_t *right,
                                  float alpha,
                                  Attitude_Quaternion_t *result)
{
    Attitude_Quaternion_t adjusted;
    float dot;
    int ret;

    if ((left == NULL) || (right == NULL) || (result == NULL)) return ERR_PARAM;
    if (!isfinite(alpha)) return ERR_PARAM;
    if ((alpha < 0.0f) || (alpha > 1.0f)) return ERR_RANGE;
    ret = validate_unit_quaternion(left);
    if (ret != ERR_OK) return ret;
    ret = validate_unit_quaternion(right);
    if (ret != ERR_OK) return ret;
    adjusted = *right;
    dot = (left->w * right->w) + (left->x * right->x) +
          (left->y * right->y) + (left->z * right->z);
    if (dot < 0.0f) {
        adjusted.w = -adjusted.w;
        adjusted.x = -adjusted.x;
        adjusted.y = -adjusted.y;
        adjusted.z = -adjusted.z;
    }
    result->w = left->w + (alpha * (adjusted.w - left->w));
    result->x = left->x + (alpha * (adjusted.x - left->x));
    result->y = left->y + (alpha * (adjusted.y - left->y));
    result->z = left->z + (alpha * (adjusted.z - left->z));
    return AttitudeMath_NormalizeQuaternion(result);
}

/** @brief Resolve a requested timestamp using chronological interpolation. */
static int get_rotation_at(uint32_t timestamp_ms,
                           Attitude_Quaternion_t *rotation)
{
    const AttitudeHistory_Entry_t *left;
    const AttitudeHistory_Entry_t *right;
    uint32_t interval_ms;
    uint32_t offset_ms;
    uint8_t index;
    int ret;

    if (rotation == NULL) return ERR_PARAM;
    if (G_attitude_history_state.count == 0U) return ERR_BUSY;
    ret = get_entry(0U, &left);
    if (ret != ERR_OK) return ret;
    ret = get_entry((uint8_t)(G_attitude_history_state.count - 1U), &right);
    if (ret != ERR_OK) return ret;
    if (ATTITUDE_HISTORY_TIME_AFTER(left->timestamp_ms, timestamp_ms) ||
        ATTITUDE_HISTORY_TIME_AFTER(timestamp_ms, right->timestamp_ms)) {
        return ERR_BUSY;
    }
    if (timestamp_ms == left->timestamp_ms) {
        *rotation = left->cumulative_rotation;
        return ERR_OK;
    }
    for (index = 1U; index < G_attitude_history_state.count; index++) {
        ret = get_entry(index, &right);
        if (ret != ERR_OK) return ret;
        if (timestamp_ms == right->timestamp_ms) {
            *rotation = right->cumulative_rotation;
            return ERR_OK;
        }
        if (ATTITUDE_HISTORY_TIME_AFTER(right->timestamp_ms, timestamp_ms)) {
            interval_ms = right->timestamp_ms - left->timestamp_ms;
            if (interval_ms == 0U) return ERR_TIMING;
            offset_ms = timestamp_ms - left->timestamp_ms;
            return interpolate_quaternion(&left->cumulative_rotation,
                &right->cumulative_rotation,
                (float)offset_ms / (float)interval_ms, rotation);
        }
        left = right;
    }
    return ERR_BUSY;
}

int AttitudeHistory_Init(void)
{
    G_attitude_history_state = (AttitudeHistory_State_t){0};
    G_attitude_history_state.cumulative_rotation.w = 1.0f;
    G_attitude_history_state.initialized = true;
    return ERR_OK;
}

int AttitudeHistory_Seed(uint32_t timestamp_ms, uint32_t sequence)
{
    bool initialized = G_attitude_history_state.initialized;

    if (!initialized) return ERR_NOT_INIT;
    G_attitude_history_state = (AttitudeHistory_State_t){0};
    G_attitude_history_state.initialized = initialized;
    G_attitude_history_state.baseline_ready = true;
    G_attitude_history_state.last_timestamp_ms = timestamp_ms;
    G_attitude_history_state.last_sequence = sequence;
    G_attitude_history_state.cumulative_rotation.w = 1.0f;
    return append_entry(timestamp_ms);
}

/** @brief Restart history after a discontinuity while preserving its boundary. */
static int restart_after_discontinuity(uint32_t timestamp_ms,
                                       uint32_t sequence)
{
    int ret = AttitudeHistory_Seed(timestamp_ms, sequence);

    if (ret != ERR_OK) return ret;
    G_attitude_history_state.has_discontinuity = true;
    G_attitude_history_state.discontinuity_timestamp_ms = timestamp_ms;
    return ERR_TIMING;
}

int AttitudeHistory_Update(uint32_t timestamp_ms, uint32_t sequence,
                           const Attitude_Vector_t *angular_rate_dps,
                           float dt_s)
{
    Attitude_Vector_t average_rate_dps;
    Attitude_Vector_t angular_rate_rad_s;
    uint32_t timestamp_delta_ms;
    float timestamp_error_ms;
    int ret;

    if (angular_rate_dps == NULL) return ERR_PARAM;
    if (!isfinite(angular_rate_dps->x) ||
        !isfinite(angular_rate_dps->y) ||
        !isfinite(angular_rate_dps->z) || !isfinite(dt_s)) return ERR_PARAM;
    if ((dt_s < ATTITUDE_DT_MIN_S) || (dt_s > ATTITUDE_DT_MAX_S)) {
        return ERR_RANGE;
    }
    if (!G_attitude_history_state.initialized) return ERR_NOT_INIT;
    if (!G_attitude_history_state.baseline_ready) {
        return AttitudeHistory_Seed(timestamp_ms, sequence);
    }
    timestamp_delta_ms = timestamp_ms -
                         G_attitude_history_state.last_timestamp_ms;
    if (((sequence - G_attitude_history_state.last_sequence) != 1U) ||
        (timestamp_delta_ms >= ATTITUDE_HISTORY_HALF_RANGE)) {
        return restart_after_discontinuity(timestamp_ms, sequence);
    }
    timestamp_error_ms = fabsf((float)timestamp_delta_ms -
                               (dt_s * 1000.0f));
    if (timestamp_error_ms > ATTITUDE_HISTORY_TIMESTAMP_TOLERANCE_MS) {
        return restart_after_discontinuity(timestamp_ms, sequence);
    }
    average_rate_dps.x = 0.5f *
        (G_attitude_history_state.last_angular_rate_dps.x + angular_rate_dps->x);
    average_rate_dps.y = 0.5f *
        (G_attitude_history_state.last_angular_rate_dps.y + angular_rate_dps->y);
    average_rate_dps.z = 0.5f *
        (G_attitude_history_state.last_angular_rate_dps.z + angular_rate_dps->z);
    angular_rate_rad_s.x = average_rate_dps.x * ATTITUDE_HISTORY_DEG_TO_RAD;
    angular_rate_rad_s.y = average_rate_dps.y * ATTITUDE_HISTORY_DEG_TO_RAD;
    angular_rate_rad_s.z = average_rate_dps.z * ATTITUDE_HISTORY_DEG_TO_RAD;
    ret = AttitudeMath_IntegrateQuaternion(
        &G_attitude_history_state.cumulative_rotation,
        &angular_rate_rad_s, dt_s);
    if (ret != ERR_OK) return ret;
    G_attitude_history_state.last_angular_rate_dps = *angular_rate_dps;
    G_attitude_history_state.last_timestamp_ms = timestamp_ms;
    G_attitude_history_state.last_sequence = sequence;
    return append_entry(timestamp_ms);
}

int AttitudeHistory_GetRelativeRotation(uint32_t from_timestamp_ms,
                                        uint32_t to_timestamp_ms,
                                        Attitude_Quaternion_t *rotation)
{
    const AttitudeHistory_Entry_t *newest;
    Attitude_Quaternion_t from_rotation;
    Attitude_Quaternion_t to_rotation;
    Attitude_Quaternion_t to_inverse;
    uint32_t interval_ms;
    int ret;

    if (rotation == NULL) return ERR_PARAM;
    if (!G_attitude_history_state.initialized) return ERR_NOT_INIT;
    interval_ms = to_timestamp_ms - from_timestamp_ms;
    if ((interval_ms >= ATTITUDE_HISTORY_HALF_RANGE) ||
        (interval_ms > ATTITUDE_HISTORY_WINDOW_MS)) return ERR_RANGE;
    if (G_attitude_history_state.count == 0U) return ERR_BUSY;
    ret = get_entry((uint8_t)(G_attitude_history_state.count - 1U), &newest);
    if (ret != ERR_OK) return ret;
    if (!ATTITUDE_HISTORY_TIME_AFTER(from_timestamp_ms, newest->timestamp_ms) &&
        ((newest->timestamp_ms - from_timestamp_ms) >
         ATTITUDE_HISTORY_WINDOW_MS)) return ERR_RANGE;
    if (G_attitude_history_state.has_discontinuity &&
        ATTITUDE_HISTORY_TIME_AFTER(
            G_attitude_history_state.discontinuity_timestamp_ms,
            from_timestamp_ms)) return ERR_TIMING;
    ret = get_rotation_at(from_timestamp_ms, &from_rotation);
    if (ret != ERR_OK) return ret;
    ret = get_rotation_at(to_timestamp_ms, &to_rotation);
    if (ret != ERR_OK) return ret;
    to_inverse.w = to_rotation.w;
    to_inverse.x = -to_rotation.x;
    to_inverse.y = -to_rotation.y;
    to_inverse.z = -to_rotation.z;
    return multiply_quaternion(&to_inverse, &from_rotation, rotation);
}
