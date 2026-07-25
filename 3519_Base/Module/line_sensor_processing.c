/**
 * @file    line_sensor_processing.c
 * @brief   Converts calibrated eight-channel data into stable line deviation
 * @version 1.0
 * @date    2026-07-24
 */

#include "line_sensor_processing.h"

#include <stdbool.h>
#include <stddef.h>

#include "Config/config_errors.h"
#include "Config/config_params.h"

static const int16_t G_line_sensor_positions_0p1_mm[LINE_SENSOR_CHANNEL_COUNT] = {
    -420, -300, -180, -60, 60, 180, 300, 420,
};

typedef struct {
    float history[3];
    float filtered_error;
    uint8_t history_count;
    bool initialized;
} LineSensorProcessing_State_t;

static LineSensorProcessing_State_t G_line_sensor_processing_state;

/** @brief Clamp a normalized deviation to the public left-negative range. */
static int clamp_error(float input, float *output)
{
    if (output == NULL) return ERR_PARAM;
    if (input < -1.0f) input = -1.0f;
    if (input > 1.0f) input = 1.0f;
    *output = input;
    return ERR_OK;
}

/** @brief Normalize one channel independently so surface gain mismatch is removed. */
static int normalize_channel(uint16_t raw, uint16_t background,
                             uint16_t line, uint16_t *normalized_out)
{
    int32_t denominator;
    int32_t normalized;

    if (normalized_out == NULL) return ERR_PARAM;
    denominator = (int32_t)line - (int32_t)background;
    if (denominator == 0) return ERR_RANGE;
    normalized = (((int32_t)raw - (int32_t)background) *
                  (int32_t)LINE_SENSOR_NORMALIZED_MAX) / denominator;
    if (normalized < 0) normalized = 0;
    if (normalized > (int32_t)LINE_SENSOR_NORMALIZED_MAX) {
        normalized = (int32_t)LINE_SENSOR_NORMALIZED_MAX;
    }
    *normalized_out = (uint16_t)normalized;
    return ERR_OK;
}

/** @brief Update the digital mask with hysteresis instead of a one-frame threshold. */
static int update_mask(uint16_t normalized, uint8_t channel,
                       uint8_t *digital_mask, uint8_t *active_count)
{
    uint8_t mask;

    if ((digital_mask == NULL) || (active_count == NULL)) return ERR_PARAM;
    mask = (uint8_t)(1U << channel);
    if ((*digital_mask & mask) == 0U) {
        if (normalized >= LINE_SENSOR_LINE_ON_THRESHOLD) *digital_mask |= mask;
    } else if (normalized <= LINE_SENSOR_LINE_OFF_THRESHOLD) {
        *digital_mask &= (uint8_t)~mask;
    }
    if ((*digital_mask & mask) != 0U) (*active_count)++;
    return ERR_OK;
}

/** @brief Return the median to reject a single-frame centroid spike. */
static int calculate_median(float input, float *median)
{
    float a;
    float b;
    float c;

    if (median == NULL) return ERR_PARAM;
    if (G_line_sensor_processing_state.history_count < 3U) {
        G_line_sensor_processing_state.history[
            G_line_sensor_processing_state.history_count++] = input;
        *median = input;
        return ERR_OK;
    }
    G_line_sensor_processing_state.history[0] =
        G_line_sensor_processing_state.history[1];
    G_line_sensor_processing_state.history[1] =
        G_line_sensor_processing_state.history[2];
    G_line_sensor_processing_state.history[2] = input;
    a = G_line_sensor_processing_state.history[0];
    b = G_line_sensor_processing_state.history[1];
    c = G_line_sensor_processing_state.history[2];
    if (a > b) { float temporary = a; a = b; b = temporary; }
    if (b > c) { float temporary = b; b = c; c = temporary; }
    if (a > b) { float temporary = a; a = b; b = temporary; }
    *median = b;
    return ERR_OK;
}

/** @brief Limit a one-frame jump before low-pass filtering it. */
static int filter_error(float candidate, float *filtered)
{
    float delta;

    if (filtered == NULL) return ERR_PARAM;
    if (G_line_sensor_processing_state.history_count <= 1U) {
        G_line_sensor_processing_state.filtered_error = candidate;
    } else {
        delta = candidate - G_line_sensor_processing_state.filtered_error;
        if (delta > LINE_SENSOR_FILTER_MAX_STEP) delta = LINE_SENSOR_FILTER_MAX_STEP;
        if (delta < -LINE_SENSOR_FILTER_MAX_STEP) delta = -LINE_SENSOR_FILTER_MAX_STEP;
        G_line_sensor_processing_state.filtered_error +=
            LINE_SENSOR_FILTER_ALPHA * delta;
    }
    return clamp_error(G_line_sensor_processing_state.filtered_error, filtered);
}

/** @brief Calculate confidence from available contrast and ambiguous wide-line coverage. */
static int calculate_confidence(uint32_t intensity_sum, uint8_t active_count,
                                float *confidence)
{
    float value;

    if (confidence == NULL) return ERR_PARAM;
    value = (float)intensity_sum / (float)LINE_SENSOR_CONFIDENCE_FULL_SUM;
    if (value > 1.0f) value = 1.0f;
    if (active_count >= LINE_SENSOR_WIDE_ACTIVE_COUNT) {
        value *= LINE_SENSOR_WIDE_CONFIDENCE_SCALE;
    }
    *confidence = value;
    return ERR_OK;
}

int LineSensorProcessing_Init(void)
{
    G_line_sensor_processing_state = (LineSensorProcessing_State_t){0};
    G_line_sensor_processing_state.initialized = true;
    return ERR_OK;
}

int LineSensorProcessing_Reset(void)
{
    if (!G_line_sensor_processing_state.initialized) return ERR_NOT_INIT;
    return LineSensorProcessing_Init();
}

int LineSensorProcessing_Calculate(
    const uint16_t raw[LINE_SENSOR_CHANNEL_COUNT],
    const LineSensor_Calibration_t *calibration, LineSensor_Data_t *data)
{
    int32_t weighted_sum = 0;
    uint32_t intensity_sum = 0U;
    uint8_t active_count = 0U;
    uint8_t channel;
    float median;
    int ret;

    if ((raw == NULL) || (calibration == NULL) || (data == NULL)) return ERR_PARAM;
    if (!G_line_sensor_processing_state.initialized) return ERR_NOT_INIT;
    for (channel = 0U; channel < LINE_SENSOR_CHANNEL_COUNT; channel++) {
        uint16_t normalized;

        ret = normalize_channel(raw[channel], calibration->background[channel],
                                calibration->line[channel], &normalized);
        if (ret != ERR_OK) return ret;
        data->normalized[channel] = normalized;
        ret = update_mask(normalized, channel, &data->digital_mask, &active_count);
        if (ret != ERR_OK) return ret;
        intensity_sum += normalized;
        weighted_sum += (int32_t)normalized *
                        G_line_sensor_positions_0p1_mm[channel];
    }
    data->active_count = active_count;
    if (intensity_sum < LINE_SENSOR_MIN_TOTAL_NORMALIZED) {
        data->status = LINE_SENSOR_STATUS_LOST;
        data->confidence = 0.0f;
        data->normalized_error = G_line_sensor_processing_state.filtered_error;
        data->filtered_error = G_line_sensor_processing_state.filtered_error;
        return ERR_OK;
    }
    data->position_0p1_mm = (int16_t)(weighted_sum / (int32_t)intensity_sum);
    ret = clamp_error((float)data->position_0p1_mm /
                      LINE_SENSOR_POSITION_LIMIT_0P1_MM,
                      &data->normalized_error);
    if (ret != ERR_OK) return ret;
    ret = calculate_median(data->normalized_error, &median);
    if (ret != ERR_OK) return ret;
    ret = filter_error(median, &data->filtered_error);
    if (ret != ERR_OK) return ret;
    ret = calculate_confidence(intensity_sum, active_count, &data->confidence);
    if (ret != ERR_OK) return ret;
    data->status = (active_count >= LINE_SENSOR_WIDE_ACTIVE_COUNT) ?
        LINE_SENSOR_STATUS_WIDE_LINE : LINE_SENSOR_STATUS_VALID;
    return ERR_OK;
}
