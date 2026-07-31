/**
 * @file    line_sensor.c
 * @brief   八路灰度标定、判线与位置解算模块实现
 * @version 1.1
 * @date    2026-07-14
 */

#include "line_sensor.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "BSP/bsp_line_sensor.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "Module/nv_storage.h"

static const int16_t G_line_sensor_positions_0p1_mm[LINE_SENSOR_CHANNEL_COUNT] = {
    -420, -300, -180, -60, 60, 180, 300, 420,
};

static LineSensor_Data_t G_line_sensor_data;
static LineSensor_Calibration_t G_line_sensor_calibration;
static uint32_t G_line_sensor_calibration_sum[LINE_SENSOR_CHANNEL_COUNT];
static LineSensor_CalibrationState_t G_line_sensor_calibration_state;
static uint16_t G_line_sensor_calibration_count;
static uint16_t G_line_sensor_startup_wait_count;
static uint16_t G_line_sensor_stale_count;
static bool G_line_sensor_background_ready;
static bool G_line_sensor_line_ready;
static bool G_line_sensor_calibration_valid;
static bool G_line_sensor_frame_received;
static bool G_line_sensor_initialized;

/* ---- 交互式标定状态 ---- */
static LineSensor_InteractiveCalibState_t G_ical_state;
static LineSensor_InteractiveCalibResult_t G_ical_result;
static uint32_t G_ical_sum[LINE_SENSOR_CHANNEL_COUNT];
static uint8_t G_ical_sample_count;
static bool G_interactive_calib_valid;

/**
 * @brief   Collect N raw ADC samples per channel from the BSP in a blocking loop.
 * @param   sums: [in/out] Accumulated sums across 8 channels, not cleared.
 * @param   count: Number of unique frames to collect.
 * @retval  ERR_OK: Samples collected.
 * @retval  ERR_NOT_INIT: BSP sensor is not initialized.
 */
static int collect_raw_samples(uint32_t sums[LINE_SENSOR_CHANNEL_COUNT],
                               uint8_t count)
{
    BSP_LineSensor_Frame_t frame;
    uint32_t last_seq;
    uint8_t collected;
    uint8_t channel;
    int ret;

    /* Seed with the latest frame to get current sequence. */
    ret = BSP_LineSensor_GetFrame(&frame);
    if (ret != ERR_OK) return ret;
    last_seq = frame.sequence;

    collected = 0U;
    while (collected < count) {
        ret = BSP_LineSensor_GetFrame(&frame);
        if (ret != ERR_OK) continue;
        if (frame.sequence == last_seq) continue;
        last_seq = frame.sequence;
        for (channel = 0U; channel < LINE_SENSOR_CHANNEL_COUNT; channel++) {
            sums[channel] += frame.raw[channel];
        }
        collected++;
    }
    return ERR_OK;
}

/**
 * @brief   Validate ADC range and contrast for every channel.
 */
static int validate_calibration(const LineSensor_Calibration_t *calibration)
{
    uint8_t channel;

    if (calibration == NULL) return ERR_PARAM;
    for (channel = 0U; channel < LINE_SENSOR_CHANNEL_COUNT; channel++) {
        uint16_t background = calibration->background[channel];
        uint16_t line = calibration->line[channel];
        uint16_t span = (background > line) ?
            (uint16_t)(background - line) : (uint16_t)(line - background);
        if ((background > LINE_SENSOR_ADC_MAX_VALUE) ||
            (line > LINE_SENSOR_ADC_MAX_VALUE)) return ERR_RANGE;
        if (span < LINE_SENSOR_CALIBRATION_MIN_SPAN) return ERR_RANGE;
    }
    return ERR_OK;
}

/**
 * @brief   Map one ADC sample to 0 (white) – 255 (black) using per-channel calibration.
 */
static int normalize_channel_255(uint16_t raw, uint16_t white_avg,
                                 uint16_t black_avg, uint16_t *normalized_out)
{
    int32_t span;
    int32_t normalized;

    if (normalized_out == NULL) return ERR_PARAM;
    span = (int32_t)white_avg - (int32_t)black_avg;
    if (span <= 0) {
        *normalized_out = 0U;
        return ERR_OK;
    }
    normalized = ((int32_t)white_avg - (int32_t)raw) * 255 / span;
    if (normalized < 0) normalized = 0;
    if (normalized > 255) normalized = 255;
    *normalized_out = (uint16_t)normalized;
    return ERR_OK;
}

/**
 * @brief   Normalize one frame and update mask, position, and status.
 *
 * When interactive calibration is valid, uses per-channel white/black averages
 * with 0-255 output and per-channel (white+black)/2 thresholds.
 * Otherwise falls back to the compiled/boot calibration with 0-1000 output.
 */
static int calculate_line_data(const uint16_t raw[LINE_SENSOR_CHANNEL_COUNT])
{
    int32_t weighted_sum = 0;
    uint32_t intensity_sum = 0U;
    uint8_t digital_mask = 0U;
    uint8_t active_count = 0U;
    uint8_t channel;

    if (G_interactive_calib_valid) {
        /* Interactive calibration: 0-255 normalization, per-channel threshold */
        for (channel = 0U; channel < LINE_SENSOR_CHANNEL_COUNT; channel++) {
            uint16_t normalized;
            uint16_t threshold = G_ical_result.threshold[channel];

            (void)normalize_channel_255(raw[channel],
                G_ical_result.white_avg[channel],
                G_ical_result.black_avg[channel], &normalized);
            G_line_sensor_data.normalized[channel] = normalized;

            if (raw[channel] < threshold) {
                digital_mask |= (uint8_t)(1U << channel);
                active_count++;
            }
            intensity_sum += normalized;
            weighted_sum += (int32_t)normalized *
                            G_line_sensor_positions_0p1_mm[channel];
        }
    } else {
        /* Legacy calibration: 0-255 normalization with hysteresis */
        for (channel = 0U; channel < LINE_SENSOR_CHANNEL_COUNT; channel++) {
            uint16_t normalized;
            uint8_t mask = (uint8_t)(1U << channel);
            uint8_t prev_bit = G_line_sensor_data.digital_mask & mask;
            int ret;

            ret = normalize_channel_255(raw[channel],
                G_line_sensor_calibration.background[channel],
                G_line_sensor_calibration.line[channel], &normalized);
            if (ret != ERR_OK) return ret;
            G_line_sensor_data.normalized[channel] = normalized;

            if (prev_bit == 0U) {
                if (normalized >= LINE_SENSOR_LINE_ON_THRESHOLD) {
                    digital_mask |= mask;
                }
            } else {
                if (normalized <= LINE_SENSOR_LINE_OFF_THRESHOLD) {
                    digital_mask &= (uint8_t)~mask;
                }
            }
            if ((digital_mask & mask) != 0U) active_count++;
            intensity_sum += normalized;
            weighted_sum += (int32_t)normalized *
                            G_line_sensor_positions_0p1_mm[channel];
        }
    }

    G_line_sensor_data.digital_mask = digital_mask;
    G_line_sensor_data.active_count = active_count;
    if (intensity_sum < LINE_SENSOR_MIN_TOTAL_NORMALIZED) {
        G_line_sensor_data.status = LINE_SENSOR_STATUS_LOST;
    } else {
        G_line_sensor_data.position_0p1_mm =
            (int16_t)(weighted_sum / (int32_t)intensity_sum);
        G_line_sensor_data.status =
            (active_count >= LINE_SENSOR_WIDE_ACTIVE_COUNT) ?
            LINE_SENSOR_STATUS_WIDE_LINE : LINE_SENSOR_STATUS_VALID;
    }
    return ERR_OK;
}

/**
 * @brief   Accumulate one valid frame for the active calibration surface.
 */
static int update_calibration(const uint16_t raw[LINE_SENSOR_CHANNEL_COUNT])
{
    uint16_t *target;
    uint8_t channel;

    if ((G_line_sensor_calibration_state !=
         LINE_SENSOR_CAL_STATE_COLLECTING_BACKGROUND) &&
        (G_line_sensor_calibration_state !=
         LINE_SENSOR_CAL_STATE_COLLECTING_LINE)) return ERR_OK;

    for (channel = 0U; channel < LINE_SENSOR_CHANNEL_COUNT; channel++) {
        G_line_sensor_calibration_sum[channel] += raw[channel];
    }
    G_line_sensor_calibration_count++;
    if (G_line_sensor_calibration_count < LINE_SENSOR_CALIBRATION_SAMPLE_COUNT) {
        return ERR_OK;
    }

    target = (G_line_sensor_calibration_state ==
              LINE_SENSOR_CAL_STATE_COLLECTING_BACKGROUND) ?
        G_line_sensor_calibration.background : G_line_sensor_calibration.line;
    for (channel = 0U; channel < LINE_SENSOR_CHANNEL_COUNT; channel++) {
        target[channel] = (uint16_t)(G_line_sensor_calibration_sum[channel] /
                                     LINE_SENSOR_CALIBRATION_SAMPLE_COUNT);
    }
    if (G_line_sensor_calibration_state ==
        LINE_SENSOR_CAL_STATE_COLLECTING_BACKGROUND) {
        G_line_sensor_background_ready = true;
        G_line_sensor_calibration_state = LINE_SENSOR_CAL_STATE_BACKGROUND_READY;
    } else {
        G_line_sensor_line_ready = true;
        G_line_sensor_calibration_state = LINE_SENSOR_CAL_STATE_LINE_READY;
    }
    if (G_line_sensor_background_ready && G_line_sensor_line_ready) {
        if (validate_calibration(&G_line_sensor_calibration) != ERR_OK) {
            G_line_sensor_calibration_valid = false;
            G_line_sensor_calibration_state = LINE_SENSOR_CAL_STATE_FAULT;
            return ERR_RANGE;
        }
        G_line_sensor_calibration_valid = true;
        G_line_sensor_calibration_state = LINE_SENSOR_CAL_STATE_READY;
    }
    return ERR_OK;
}

/**
 * @brief   Commit raw metadata, handle faults/calibration, and calculate data.
 */
static int process_frame(const uint16_t raw[LINE_SENSOR_CHANNEL_COUNT],
                         uint32_t sequence, uint32_t fault_flags)
{
    uint8_t channel;

    for (channel = 0U; channel < LINE_SENSOR_CHANNEL_COUNT; channel++) {
        G_line_sensor_data.raw[channel] = raw[channel];
    }
    G_line_sensor_data.sequence = sequence;
    G_line_sensor_frame_received = true;
    if (fault_flags != 0U) {
        if ((G_line_sensor_calibration_state ==
             LINE_SENSOR_CAL_STATE_COLLECTING_BACKGROUND) ||
            (G_line_sensor_calibration_state ==
             LINE_SENSOR_CAL_STATE_COLLECTING_LINE)) {
            G_line_sensor_calibration_state = LINE_SENSOR_CAL_STATE_FAULT;
        }
        G_line_sensor_data.status = LINE_SENSOR_STATUS_HARDWARE_FAULT;
        return ERR_FAULT;
    }
    (void)update_calibration(raw);
    if ((G_line_sensor_calibration_state ==
         LINE_SENSOR_CAL_STATE_COLLECTING_BACKGROUND) ||
        (G_line_sensor_calibration_state ==
         LINE_SENSOR_CAL_STATE_COLLECTING_LINE)) {
        G_line_sensor_data.status = LINE_SENSOR_STATUS_CALIBRATION_INVALID;
        return ERR_BUSY;
    }
    /* Require either interactive or legacy calibration. */
    if (!G_interactive_calib_valid && !G_line_sensor_calibration_valid) {
        G_line_sensor_data.status = LINE_SENSOR_STATUS_CALIBRATION_INVALID;
        return ERR_OK;
    }
    return calculate_line_data(raw);
}

/**
 * @brief   Load the reviewed calibration compiled into the firmware.
 */
static int load_compiled_calibration(void)
{
#if LINE_SENSOR_COMPILED_CALIBRATION_VALID
    const LineSensor_Calibration_t k_calibration = {
        .background = LINE_SENSOR_COMPILED_BACKGROUND_VALUES,
        .line = LINE_SENSOR_COMPILED_LINE_VALUES,
    };
    return LineSensor_SetCalibration(&k_calibration);
#else
    (void)validate_calibration;
    return ERR_BUSY;
#endif
}

/**
 * @brief   Validate sequence progression and accumulate skipped frames.
 */
static int update_sequence_diagnostics(uint32_t sequence, bool validate_order)
{
    uint32_t dropped_delta;
    uint32_t sequence_delta;

    if (!G_line_sensor_frame_received) return ERR_OK;
    sequence_delta = sequence - G_line_sensor_data.sequence;
    if ((sequence_delta == 0U) ||
        (validate_order && (sequence_delta > INT32_MAX))) return ERR_RANGE;
    if (sequence_delta <= 1U) return ERR_OK;
    dropped_delta = sequence_delta - 1U;
    if (G_line_sensor_data.dropped_frames > UINT32_MAX - dropped_delta) {
        G_line_sensor_data.dropped_frames = UINT32_MAX;
    } else {
        G_line_sensor_data.dropped_frames += dropped_delta;
    }
    return ERR_OK;
}

/* ---- Public API (unchanged signatures) ---- */

int LineSensor_Init(void)
{
    uint8_t channel;
    int ret;

    if (G_line_sensor_initialized) return ERR_BUSY;

    for (channel = 0U; channel < LINE_SENSOR_CHANNEL_COUNT; channel++) {
        G_line_sensor_data.raw[channel] = 0U;
        G_line_sensor_data.normalized[channel] = 0U;
        G_line_sensor_calibration.background[channel] = 0U;
        G_line_sensor_calibration.line[channel] = 0U;
        G_line_sensor_calibration_sum[channel] = 0U;
    }
    G_line_sensor_data.sequence = 0U;
    G_line_sensor_data.dropped_frames = 0U;
    G_line_sensor_data.position_0p1_mm = 0;
    G_line_sensor_data.digital_mask = 0U;
    G_line_sensor_data.active_count = 0U;
    G_line_sensor_data.status = LINE_SENSOR_STATUS_CALIBRATION_INVALID;
    G_line_sensor_calibration_state = LINE_SENSOR_CAL_STATE_IDLE;
    G_line_sensor_calibration_count = 0U;
    G_line_sensor_startup_wait_count = 0U;
    G_line_sensor_stale_count = 0U;
    G_line_sensor_background_ready = false;
    G_line_sensor_line_ready = false;
    G_line_sensor_calibration_valid = false;
    G_line_sensor_frame_received = false;
    G_line_sensor_initialized = true;
    G_ical_state = LINE_SENSOR_ICAL_STATE_IDLE;
    G_interactive_calib_valid = false;

    (void)NvStorage_Init();
    if (NvStorage_IsValid()) {
        (void)NvStorage_LoadCalibration(&G_ical_result);
        G_interactive_calib_valid = true;
    }

    ret = load_compiled_calibration();
    if ((ret != ERR_OK) && (ret != ERR_BUSY)) {
        G_line_sensor_initialized = false;
        G_line_sensor_calibration_valid = false;
        G_line_sensor_calibration_state = LINE_SENSOR_CAL_STATE_FAULT;
        return ret;
    }
    return ERR_OK;
}

int LineSensor_DeInit(void)
{
    if (!G_line_sensor_initialized) return ERR_NOT_INIT;
    G_line_sensor_initialized = false;
    G_line_sensor_calibration_valid = false;
    G_interactive_calib_valid = false;
    G_line_sensor_data.status = LINE_SENSOR_STATUS_CALIBRATION_INVALID;
    return ERR_OK;
}

int LineSensor_SelfTest(void)
{
    int ret;

    if (!G_line_sensor_initialized) return ERR_NOT_INIT;
    ret = BSP_LineSensor_SelfTest();
    if (ret != ERR_OK) return ret;
    if (G_line_sensor_data.status == LINE_SENSOR_STATUS_HARDWARE_FAULT) {
        return ERR_FAULT;
    }
    return ERR_OK;
}

int LineSensor_Service(void)
{
    BSP_LineSensor_Frame_t frame;
    int ret;

    if (!G_line_sensor_initialized) return ERR_NOT_INIT;
    ret = BSP_LineSensor_GetFrame(&frame);
    if ((ret == ERR_BUSY) && !G_line_sensor_frame_received) {
        if (G_line_sensor_startup_wait_count < UINT16_MAX) {
            G_line_sensor_startup_wait_count++;
        }
        if (G_line_sensor_startup_wait_count >=
            LINE_SENSOR_STARTUP_SERVICE_LIMIT) {
            G_line_sensor_data.status = LINE_SENSOR_STATUS_HARDWARE_FAULT;
            return ERR_TIMEOUT;
        }
        return ERR_BUSY;
    }
    if (ret != ERR_OK) return ret;
    if (frame.sequence == G_line_sensor_data.sequence) {
        if (G_line_sensor_stale_count < UINT16_MAX) G_line_sensor_stale_count++;
        if (G_line_sensor_stale_count >= LINE_SENSOR_STALE_SERVICE_LIMIT) {
            G_line_sensor_data.status = LINE_SENSOR_STATUS_STALE;
            return ERR_TIMEOUT;
        }
        return ERR_BUSY;
    }
    G_line_sensor_startup_wait_count = 0U;
    G_line_sensor_stale_count = 0U;
    ret = update_sequence_diagnostics(frame.sequence, false);
    if (ret != ERR_OK) return ret;
    return process_frame(frame.raw, frame.sequence, frame.fault_flags);
}

int LineSensor_GetData(LineSensor_Data_t *data)
{
    if (data == NULL) return ERR_PARAM;
    if (!G_line_sensor_initialized) return ERR_NOT_INIT;
    if (!G_line_sensor_frame_received) return ERR_BUSY;
    *data = G_line_sensor_data;
    return ERR_OK;
}

int LineSensor_StartCalibration(LineSensor_CalibrationTarget_t target)
{
    uint8_t channel;

    if ((target != LINE_SENSOR_CALIBRATION_BACKGROUND) &&
        (target != LINE_SENSOR_CALIBRATION_LINE)) return ERR_PARAM;
    if (!G_line_sensor_initialized) return ERR_NOT_INIT;
    if ((G_line_sensor_calibration_state ==
         LINE_SENSOR_CAL_STATE_COLLECTING_BACKGROUND) ||
        (G_line_sensor_calibration_state ==
         LINE_SENSOR_CAL_STATE_COLLECTING_LINE)) return ERR_BUSY;

    for (channel = 0U; channel < LINE_SENSOR_CHANNEL_COUNT; channel++) {
        G_line_sensor_calibration_sum[channel] = 0U;
    }
    G_line_sensor_calibration_count = 0U;
    G_line_sensor_calibration_state =
        (target == LINE_SENSOR_CALIBRATION_BACKGROUND) ?
        LINE_SENSOR_CAL_STATE_COLLECTING_BACKGROUND :
        LINE_SENSOR_CAL_STATE_COLLECTING_LINE;
    return ERR_OK;
}

int LineSensor_GetCalibrationState(LineSensor_CalibrationState_t *state,
                                   uint16_t *sample_count)
{
    if ((state == NULL) || (sample_count == NULL)) return ERR_PARAM;
    if (!G_line_sensor_initialized) return ERR_NOT_INIT;
    *state = G_line_sensor_calibration_state;
    *sample_count = G_line_sensor_calibration_count;
    return ERR_OK;
}

int LineSensor_SetCalibration(const LineSensor_Calibration_t *calibration)
{
    int ret;

    if (calibration == NULL) return ERR_PARAM;
    if (!G_line_sensor_initialized) return ERR_NOT_INIT;
    ret = validate_calibration(calibration);
    if (ret != ERR_OK) return ret;
    G_line_sensor_calibration = *calibration;
    G_line_sensor_background_ready = true;
    G_line_sensor_line_ready = true;
    G_line_sensor_calibration_valid = true;
    G_line_sensor_calibration_state = LINE_SENSOR_CAL_STATE_READY;
    return ERR_OK;
}

int LineSensor_GetCalibration(LineSensor_Calibration_t *calibration)
{
    if (calibration == NULL) return ERR_PARAM;
    if (!G_line_sensor_initialized) return ERR_NOT_INIT;
    if (!G_line_sensor_background_ready && !G_line_sensor_line_ready) {
        return ERR_BUSY;
    }
    *calibration = G_line_sensor_calibration;
    return ERR_OK;
}

int LineSensor_ProcessRaw(const uint16_t raw[LINE_SENSOR_CHANNEL_COUNT],
                          uint32_t sequence)
{
    uint8_t channel;
    int ret;

    if (raw == NULL) return ERR_PARAM;
    if (!G_line_sensor_initialized) return ERR_NOT_INIT;
    for (channel = 0U; channel < LINE_SENSOR_CHANNEL_COUNT; channel++) {
        if (raw[channel] > LINE_SENSOR_ADC_MAX_VALUE) return ERR_RANGE;
    }
    ret = update_sequence_diagnostics(sequence, true);
    if (ret != ERR_OK) return ret;
    G_line_sensor_stale_count = 0U;
    return process_frame(raw, sequence, 0U);
}

/* ---- Interactive calibration API ---- */

int LineSensor_StartInteractiveCalib(void)
{
    uint8_t channel;

    if (!G_line_sensor_initialized) return ERR_NOT_INIT;
    if (G_ical_state != LINE_SENSOR_ICAL_STATE_IDLE) return ERR_BUSY;

    for (channel = 0U; channel < LINE_SENSOR_CHANNEL_COUNT; channel++) {
        G_ical_result.white_avg[channel] = 0U;
        G_ical_result.black_avg[channel] = 0U;
        G_ical_result.threshold[channel] = 0U;
    }
    G_ical_state = LINE_SENSOR_ICAL_STATE_AWAIT_WHITE;
    return ERR_OK;
}

LineSensor_InteractiveCalibState_t LineSensor_GetInteractiveCalibState(void)
{
    return G_ical_state;
}

int LineSensor_InteractiveCalibConfirm(void)
{
    uint8_t channel;
    int ret;

    if (!G_line_sensor_initialized) return ERR_NOT_INIT;

    if (G_ical_state == LINE_SENSOR_ICAL_STATE_AWAIT_WHITE) {
        memset(G_ical_sum, 0, sizeof(G_ical_sum));
        G_ical_sample_count = 0U;
        G_ical_state = LINE_SENSOR_ICAL_STATE_SAMPLING_WHITE;

        ret = collect_raw_samples(G_ical_sum, LINE_SENSOR_CALIB_SAMPLE_COUNT);
        if (ret != ERR_OK) {
            G_ical_state = LINE_SENSOR_ICAL_STATE_FAULT;
            return ret;
        }
        for (channel = 0U; channel < LINE_SENSOR_CHANNEL_COUNT; channel++) {
            G_ical_result.white_avg[channel] =
                (uint16_t)(G_ical_sum[channel] / LINE_SENSOR_CALIB_SAMPLE_COUNT);
        }
        G_ical_state = LINE_SENSOR_ICAL_STATE_AWAIT_BLACK;
        return ERR_OK;
    }

    if (G_ical_state == LINE_SENSOR_ICAL_STATE_AWAIT_BLACK) {
        memset(G_ical_sum, 0, sizeof(G_ical_sum));
        G_ical_sample_count = 0U;
        G_ical_state = LINE_SENSOR_ICAL_STATE_SAMPLING_BLACK;

        ret = collect_raw_samples(G_ical_sum, LINE_SENSOR_CALIB_SAMPLE_COUNT);
        if (ret != ERR_OK) {
            G_ical_state = LINE_SENSOR_ICAL_STATE_FAULT;
            return ret;
        }
        for (channel = 0U; channel < LINE_SENSOR_CHANNEL_COUNT; channel++) {
            G_ical_result.black_avg[channel] =
                (uint16_t)(G_ical_sum[channel] / LINE_SENSOR_CALIB_SAMPLE_COUNT);
            G_ical_result.threshold[channel] =
                (uint16_t)(((uint32_t)G_ical_result.white_avg[channel] +
                            (uint32_t)G_ical_result.black_avg[channel]) / 2U);
        }
        G_interactive_calib_valid = true;
        G_ical_state = LINE_SENSOR_ICAL_STATE_DONE;
        return ERR_OK;
    }

    return ERR_BUSY;
}

int LineSensor_InteractiveCalibCancel(void)
{
    G_ical_state = LINE_SENSOR_ICAL_STATE_IDLE;
    return ERR_OK;
}

uint8_t LineSensor_GetInteractiveCalibProgress(void)
{
    if ((G_ical_state != LINE_SENSOR_ICAL_STATE_SAMPLING_WHITE) &&
        (G_ical_state != LINE_SENSOR_ICAL_STATE_SAMPLING_BLACK)) {
        return 0U;
    }
    return G_ical_sample_count;
}

int LineSensor_GetInteractiveCalibResult(
    LineSensor_InteractiveCalibResult_t *result)
{
    if (result == NULL) return ERR_PARAM;
    if (G_ical_state != LINE_SENSOR_ICAL_STATE_DONE) return ERR_BUSY;
    *result = G_ical_result;
    return ERR_OK;
}

bool LineSensor_IsInteractiveCalibValid(void)
{
    return G_interactive_calib_valid;
}
