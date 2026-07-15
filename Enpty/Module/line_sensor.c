/**
 * @file    line_sensor.c
 * @brief   八路灰度标定、判线与位置解算模块实现
 * @version 1.0
 * @date    2026-07-14
 */

#include "line_sensor.h"

#include <stdbool.h>
#include <stddef.h>

#include "BSP/bsp_line_sensor.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "System/sys_time.h"

static const int16_t G_line_sensor_positions_0p1_mm[LINE_SENSOR_CHANNEL_COUNT] = {
    -420, -300, -180, -60, 60, 180, 300, 420,
};

static LineSensor_Data_t G_line_sensor_data;
static LineSensor_Calibration_t G_line_sensor_calibration;
static uint32_t G_line_sensor_calibration_sum[LINE_SENSOR_CHANNEL_COUNT];
static LineSensor_CalibrationState_t G_line_sensor_calibration_state;
static uint16_t G_line_sensor_calibration_count;
static uint32_t G_line_sensor_initialized_ms;
static uint32_t G_line_sensor_last_frame_ms;
static bool G_line_sensor_background_ready;
static bool G_line_sensor_line_ready;
static bool G_line_sensor_calibration_valid;
static bool G_line_sensor_frame_received;
static bool G_line_sensor_initialized;

/**
 * @brief   Validate ADC range and contrast for every channel.
 * @param   calibration: Candidate two-surface calibration.
 * @retval  ERR_OK: Calibration is usable.
 * @retval  ERR_PARAM: calibration is NULL.
 * @retval  ERR_RANGE: A value or contrast span is invalid.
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
 * @brief   Map one ADC sample to background=0 and line=1000.
 * @param   raw: ADC sample.
 * @param   background: Calibrated background sample.
 * @param   line: Calibrated line sample.
 * @param   normalized_out: [out] Clamped normalized value.
 * @retval  ERR_OK: Value normalized.
 * @retval  ERR_PARAM: normalized_out is NULL.
 * @retval  ERR_RANGE: Calibration denominator is zero.
 */
static int normalize_channel(uint16_t raw, uint16_t background,
                             uint16_t line, uint16_t *normalized_out)
{
    int32_t numerator;
    int32_t denominator;
    int32_t normalized;

    if (normalized_out == NULL) return ERR_PARAM;
    denominator = (int32_t)line - (int32_t)background;
    if (denominator == 0) return ERR_RANGE;
    numerator = ((int32_t)raw - (int32_t)background) *
                (int32_t)LINE_SENSOR_NORMALIZED_MAX;
    normalized = numerator / denominator;
    if (normalized < 0) normalized = 0;
    if (normalized > (int32_t)LINE_SENSOR_NORMALIZED_MAX) {
        normalized = (int32_t)LINE_SENSOR_NORMALIZED_MAX;
    }
    *normalized_out = (uint16_t)normalized;
    return ERR_OK;
}

/**
 * @brief   Accumulate one valid frame for the active calibration surface.
 * @param   raw: Fault-free CH1 through CH8 samples.
 * @retval  ERR_OK: Sample accepted or no calibration is active.
 * @retval  ERR_RANGE: Completed two-surface calibration is invalid.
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
 * @brief   Normalize one frame and update mask, position, and status.
 * @param   raw: Fault-free CH1 through CH8 samples.
 * @retval  ERR_OK: Public data updated.
 * @retval  ERR_RANGE: A calibration denominator is invalid.
 */
static int calculate_line_data(const uint16_t raw[LINE_SENSOR_CHANNEL_COUNT])
{
    int32_t weighted_sum = 0;
    uint32_t intensity_sum = 0U;
    uint8_t digital_mask = G_line_sensor_data.digital_mask;
    uint8_t active_count = 0U;
    uint8_t channel;
    int ret;

    for (channel = 0U; channel < LINE_SENSOR_CHANNEL_COUNT; channel++) {
        uint16_t normalized;
        uint8_t mask = (uint8_t)(1U << channel);

        ret = normalize_channel(raw[channel],
            G_line_sensor_calibration.background[channel],
            G_line_sensor_calibration.line[channel], &normalized);
        if (ret != ERR_OK) return ret;
        G_line_sensor_data.normalized[channel] = normalized;
        if ((digital_mask & mask) == 0U) {
            if (normalized >= LINE_SENSOR_LINE_ON_THRESHOLD) digital_mask |= mask;
        } else if (normalized <= LINE_SENSOR_LINE_OFF_THRESHOLD) {
            digital_mask &= (uint8_t)~mask;
        }
        if ((digital_mask & mask) != 0U) active_count++;
        intensity_sum += normalized;
        weighted_sum += (int32_t)normalized *
                        G_line_sensor_positions_0p1_mm[channel];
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
 * @brief   Commit raw metadata, handle faults/calibration, and calculate data.
 * @param   raw: CH1 through CH8 samples.
 * @param   sequence: Frame sequence including valid wrap to zero.
 * @param   fault_flags: BSP fault bitmap.
 * @retval  ERR_OK: Frame handled.
 * @retval  ERR_BUSY: Calibration collection remains active.
 * @retval  ERR_FAULT: Hardware fault present.
 */
static int process_frame(const uint16_t raw[LINE_SENSOR_CHANNEL_COUNT],
                         uint32_t sequence, uint32_t fault_flags)
{
    uint8_t channel;
    int ret;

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
    ret = update_calibration(raw);
    if ((G_line_sensor_calibration_state ==
         LINE_SENSOR_CAL_STATE_COLLECTING_BACKGROUND) ||
        (G_line_sensor_calibration_state ==
         LINE_SENSOR_CAL_STATE_COLLECTING_LINE)) {
        G_line_sensor_data.status = LINE_SENSOR_STATUS_CALIBRATION_INVALID;
        return ERR_BUSY;
    }
    if (!G_line_sensor_calibration_valid) {
        G_line_sensor_data.status = LINE_SENSOR_STATUS_CALIBRATION_INVALID;
        return ret;
    }
    return calculate_line_data(raw);
}

/**
 * @brief   Load the reviewed calibration compiled into the firmware.
 * @retval  ERR_OK: Calibration loaded.
 * @retval  ERR_BUSY: Compile-time calibration is intentionally disabled.
 * @retval  ERR_RANGE: Compiled values fail validation.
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
    return ERR_BUSY;
#endif
}

/**
 * @brief   Validate sequence progression and accumulate skipped frames.
 * @param   sequence: Incoming frame sequence.
 * @param   validate_order: Reject backward jumps in offline replay when true.
 * @retval  ERR_OK: Sequence is usable and diagnostics were updated.
 * @retval  ERR_RANGE: Duplicate or backward offline sequence.
 * @note    dropped_frames saturates instead of wrapping diagnostics to zero.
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

int LineSensor_Init(void)
{
    uint32_t now_ms;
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
    ret = SysTime_GetMs(&now_ms);
    if (ret != ERR_OK) return ret;
    G_line_sensor_initialized_ms = now_ms;
    G_line_sensor_last_frame_ms = now_ms;
    G_line_sensor_background_ready = false;
    G_line_sensor_line_ready = false;
    G_line_sensor_calibration_valid = false;
    G_line_sensor_frame_received = false;
    G_line_sensor_initialized = true;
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
    uint32_t now_ms;
    int ret;

    if (!G_line_sensor_initialized) return ERR_NOT_INIT;
    ret = SysTime_GetMs(&now_ms);
    if (ret != ERR_OK) return ret;
    ret = BSP_LineSensor_GetFrame(&frame);
    if ((ret == ERR_BUSY) && !G_line_sensor_frame_received) {
        if ((now_ms - G_line_sensor_initialized_ms) >=
            LINE_SENSOR_STARTUP_TIMEOUT_MS) {
            G_line_sensor_data.status = LINE_SENSOR_STATUS_HARDWARE_FAULT;
            return ERR_TIMEOUT;
        }
        return ERR_BUSY;
    }
    if (ret != ERR_OK) return ret;
    if (frame.sequence == G_line_sensor_data.sequence) {
        if ((now_ms - G_line_sensor_last_frame_ms) >=
            LINE_SENSOR_STALE_TIMEOUT_MS) {
            G_line_sensor_data.status = LINE_SENSOR_STATUS_STALE;
            return ERR_TIMEOUT;
        }
        return ERR_BUSY;
    }
    G_line_sensor_last_frame_ms = now_ms;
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
    uint32_t now_ms;
    uint8_t channel;
    int ret;

    if (raw == NULL) return ERR_PARAM;
    if (!G_line_sensor_initialized) return ERR_NOT_INIT;
    for (channel = 0U; channel < LINE_SENSOR_CHANNEL_COUNT; channel++) {
        if (raw[channel] > LINE_SENSOR_ADC_MAX_VALUE) return ERR_RANGE;
    }
    ret = update_sequence_diagnostics(sequence, true);
    if (ret != ERR_OK) return ret;
    ret = SysTime_GetMs(&now_ms);
    if (ret != ERR_OK) return ret;
    G_line_sensor_last_frame_ms = now_ms;
    return process_frame(raw, sequence, 0U);
}
