/**
 * @file  test_line_sensor.c
 * @brief 八路灰度模块算法边界测试桩
 */

#ifdef INCLUDE_TESTS

#include "test_line_sensor.h"

#include <stddef.h>
#include <stdint.h>

#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "Module/line_sensor.h"

static const LineSensor_Calibration_t k_test_calibration = {
    .background = {3000U, 3000U, 3000U, 3000U, 3000U, 3000U, 3000U, 3000U},
    .line = {1000U, 1000U, 1000U, 1000U, 1000U, 1000U, 1000U, 1000U},
};

/** @brief Reset the module so every test owns its lifecycle. */
static int reset_module(void)
{
    int ret = LineSensor_DeInit();
    if ((ret != ERR_OK) && (ret != ERR_NOT_INIT)) return ret;
    return LineSensor_Init();
}

/** @brief Verify entry checks and calls before initialization. */
static int test_entry_checks(void)
{
    int ret = LineSensor_DeInit();
    if ((ret != ERR_OK) && (ret != ERR_NOT_INIT)) return ret;
    if (LineSensor_GetData(NULL) != ERR_PARAM) return ERR_FAULT;
    if (LineSensor_ProcessRaw(NULL, 1U) != ERR_PARAM) return ERR_FAULT;
    if (LineSensor_StartCalibration(LINE_SENSOR_CALIBRATION_BACKGROUND) !=
        ERR_NOT_INIT) return ERR_FAULT;
    return ERR_OK;
}

/** @brief Verify center position, line loss, and wide-line status. */
static int test_position_status(void)
{
    const uint16_t k_center[LINE_SENSOR_CHANNEL_COUNT] = {
        3000U, 3000U, 3000U, 1000U, 1000U, 3000U, 3000U, 3000U,
    };
    const uint16_t k_background[LINE_SENSOR_CHANNEL_COUNT] = {
        3000U, 3000U, 3000U, 3000U, 3000U, 3000U, 3000U, 3000U,
    };
    const uint16_t k_wide[LINE_SENSOR_CHANNEL_COUNT] = {
        1000U, 1000U, 1000U, 1000U, 1000U, 1000U, 3000U, 3000U,
    };
    LineSensor_Data_t data;
    int ret = reset_module();

    if (ret != ERR_OK) return ret;
    ret = LineSensor_SetCalibration(&k_test_calibration);
    if (ret != ERR_OK) return ret;
    ret = LineSensor_ProcessRaw(k_center, 1U);
    if (ret != ERR_OK) return ret;
    ret = LineSensor_GetData(&data);
    if (ret != ERR_OK) return ret;
    if ((data.position_0p1_mm != 0) || (data.digital_mask != 0x18U) ||
        (data.status != LINE_SENSOR_STATUS_VALID)) return ERR_FAULT;
    ret = LineSensor_ProcessRaw(k_background, 2U);
    if (ret != ERR_OK) return ret;
    ret = LineSensor_GetData(&data);
    if ((ret != ERR_OK) || (data.status != LINE_SENSOR_STATUS_LOST)) return ERR_FAULT;
    ret = LineSensor_ProcessRaw(k_wide, 3U);
    if (ret != ERR_OK) return ret;
    ret = LineSensor_GetData(&data);
    if ((ret != ERR_OK) ||
        (data.status != LINE_SENSOR_STATUS_WIDE_LINE)) return ERR_FAULT;
    return ERR_OK;
}

/** @brief Verify both calibration polarities and normalization clamps. */
static int test_polarity_and_clamp(void)
{
    const LineSensor_Calibration_t k_forward = {
        .background = {1000U, 1000U, 1000U, 1000U, 1000U, 1000U, 1000U, 1000U},
        .line = {3000U, 3000U, 3000U, 3000U, 3000U, 3000U, 3000U, 3000U},
    };
    const uint16_t k_high[LINE_SENSOR_CHANNEL_COUNT] = {
        4095U, 1000U, 1000U, 1000U, 1000U, 1000U, 1000U, 1000U,
    };
    const uint16_t k_low[LINE_SENSOR_CHANNEL_COUNT] = {
        0U, 3000U, 3000U, 3000U, 3000U, 3000U, 3000U, 3000U,
    };
    LineSensor_Data_t data;
    int ret = reset_module();

    if (ret != ERR_OK) return ret;
    ret = LineSensor_SetCalibration(&k_forward);
    if (ret != ERR_OK) return ret;
    ret = LineSensor_ProcessRaw(k_high, 1U);
    if (ret != ERR_OK) return ret;
    ret = LineSensor_GetData(&data);
    if ((ret != ERR_OK) || (data.normalized[0] != 1000U)) return ERR_FAULT;
    ret = LineSensor_SetCalibration(&k_test_calibration);
    if (ret != ERR_OK) return ret;
    ret = LineSensor_ProcessRaw(k_low, 2U);
    if (ret != ERR_OK) return ret;
    ret = LineSensor_GetData(&data);
    if ((ret != ERR_OK) || (data.normalized[0] != 1000U)) return ERR_FAULT;
    return ERR_OK;
}

/** @brief Verify threshold hysteresis holds state inside the dead band. */
static int test_hysteresis(void)
{
    uint16_t raw[LINE_SENSOR_CHANNEL_COUNT] = {
        3000U, 3000U, 3000U, 3000U, 3000U, 3000U, 3000U, 3000U,
    };
    LineSensor_Data_t data;
    int ret = reset_module();

    if (ret != ERR_OK) return ret;
    ret = LineSensor_SetCalibration(&k_test_calibration);
    if (ret != ERR_OK) return ret;
    raw[0] = 1600U;
    ret = LineSensor_ProcessRaw(raw, 1U);
    if (ret != ERR_OK) return ret;
    raw[0] = 2000U;
    ret = LineSensor_ProcessRaw(raw, 2U);
    if (ret != ERR_OK) return ret;
    ret = LineSensor_GetData(&data);
    if ((ret != ERR_OK) || ((data.digital_mask & 0x01U) == 0U)) return ERR_FAULT;
    raw[0] = 2400U;
    ret = LineSensor_ProcessRaw(raw, 3U);
    if (ret != ERR_OK) return ret;
    ret = LineSensor_GetData(&data);
    if ((ret != ERR_OK) || ((data.digital_mask & 0x01U) != 0U)) return ERR_FAULT;
    return ERR_OK;
}

/** @brief Verify a single line moves monotonically from CH1 to CH8. */
static int test_channel_order(void)
{
    uint16_t raw[LINE_SENSOR_CHANNEL_COUNT];
    LineSensor_Data_t data;
    int16_t position_previous = INT16_MIN;
    uint8_t active_channel;
    uint8_t channel;
    int ret = reset_module();

    if (ret != ERR_OK) return ret;
    ret = LineSensor_SetCalibration(&k_test_calibration);
    if (ret != ERR_OK) return ret;
    for (active_channel = 0U; active_channel < LINE_SENSOR_CHANNEL_COUNT;
         active_channel++) {
        for (channel = 0U; channel < LINE_SENSOR_CHANNEL_COUNT; channel++) {
            raw[channel] = (channel == active_channel) ? 1000U : 3000U;
        }
        ret = LineSensor_ProcessRaw(raw, (uint32_t)active_channel + 1U);
        if (ret != ERR_OK) return ret;
        ret = LineSensor_GetData(&data);
        if ((ret != ERR_OK) ||
            (data.position_0p1_mm <= position_previous)) return ERR_FAULT;
        position_previous = data.position_0p1_mm;
    }
    return ERR_OK;
}

/** @brief Verify left-negative normalization, filtering, and loss semantics. */
static int test_normalized_filtered_error(void)
{
    const uint16_t k_left[LINE_SENSOR_CHANNEL_COUNT] = {
        1000U, 3000U, 3000U, 3000U, 3000U, 3000U, 3000U, 3000U,
    };
    const uint16_t k_center[LINE_SENSOR_CHANNEL_COUNT] = {
        3000U, 3000U, 3000U, 1000U, 1000U, 3000U, 3000U, 3000U,
    };
    const uint16_t k_background[LINE_SENSOR_CHANNEL_COUNT] = {
        3000U, 3000U, 3000U, 3000U, 3000U, 3000U, 3000U, 3000U,
    };
    LineSensor_Data_t data;
    int ret = reset_module();

    if (ret != ERR_OK) return ret;
    ret = LineSensor_SetCalibration(&k_test_calibration);
    if (ret != ERR_OK) return ret;
    ret = LineSensor_ProcessRaw(k_left, 1U);
    if (ret != ERR_OK) return ret;
    ret = LineSensor_GetData(&data);
    if ((ret != ERR_OK) || (data.normalized_error >= -0.99f) ||
        (data.filtered_error >= -0.99f) || (data.confidence <= 0.0f)) {
        return ERR_FAULT;
    }
    ret = LineSensor_ProcessRaw(k_background, 2U);
    if (ret != ERR_OK) return ret;
    ret = LineSensor_GetData(&data);
    if ((ret != ERR_OK) || (data.status != LINE_SENSOR_STATUS_LOST) ||
        (data.confidence != 0.0f) || (data.filtered_error >= -0.99f)) {
        return ERR_FAULT;
    }
    ret = LineSensor_ProcessRaw(k_center, 3U);
    if (ret != ERR_OK) return ret;
    ret = LineSensor_ProcessRaw(k_left, 4U);
    if (ret != ERR_OK) return ret;
    ret = LineSensor_ProcessRaw(k_center, 5U);
    if (ret != ERR_OK) return ret;
    ret = LineSensor_GetData(&data);
    if ((ret != ERR_OK) || (data.filtered_error < -0.20f) ||
        (data.filtered_error > 0.20f)) return ERR_FAULT;
    return ERR_OK;
}

/** @brief Verify invalid spans, duplicate sequences, and range checks. */
static int test_invalid_ranges(void)
{
    const LineSensor_Calibration_t k_invalid = {
        .background = {1000U, 1000U, 1000U, 1000U, 1000U, 1000U, 1000U, 1000U},
        .line = {1001U, 1001U, 1001U, 1001U, 1001U, 1001U, 1001U, 1001U},
    };
    const uint16_t k_raw[LINE_SENSOR_CHANNEL_COUNT] = {
        3000U, 3000U, 3000U, 3000U, 3000U, 3000U, 3000U, 3000U,
    };
    int ret = reset_module();

    if (ret != ERR_OK) return ret;
    if (LineSensor_SetCalibration(&k_invalid) != ERR_RANGE) return ERR_FAULT;
    ret = LineSensor_SetCalibration(&k_test_calibration);
    if (ret != ERR_OK) return ret;
    ret = LineSensor_ProcessRaw(k_raw, 1U);
    if (ret != ERR_OK) return ret;
    ret = LineSensor_ProcessRaw(k_raw, 4U);
    if (ret != ERR_OK) return ret;
    {
        LineSensor_Data_t data;
        ret = LineSensor_GetData(&data);
        if ((ret != ERR_OK) || (data.dropped_frames != 2U)) return ERR_FAULT;
    }
    if (LineSensor_ProcessRaw(k_raw, 4U) != ERR_RANGE) return ERR_FAULT;
    if (LineSensor_ProcessRaw(k_raw, UINT32_MAX) != ERR_RANGE) return ERR_FAULT;
    ret = reset_module();
    if (ret != ERR_OK) return ret;
    ret = LineSensor_SetCalibration(&k_test_calibration);
    if (ret != ERR_OK) return ret;
    ret = LineSensor_ProcessRaw(k_raw, UINT32_MAX);
    if (ret != ERR_OK) return ret;
    if (LineSensor_ProcessRaw(k_raw, 0U) != ERR_OK) return ERR_FAULT;
    return ERR_OK;
}

/** @brief Verify both 64-frame calibration phases and partial reads. */
static int test_calibration_state_machine(void)
{
    const uint16_t k_background[LINE_SENSOR_CHANNEL_COUNT] = {
        3000U, 3000U, 3000U, 3000U, 3000U, 3000U, 3000U, 3000U,
    };
    const uint16_t k_line[LINE_SENSOR_CHANNEL_COUNT] = {
        1000U, 1000U, 1000U, 1000U, 1000U, 1000U, 1000U, 1000U,
    };
    LineSensor_Calibration_t calibration;
    LineSensor_CalibrationState_t state;
    uint16_t sample_count;
    uint32_t sequence = 1U;
    uint16_t sample;
    int ret = reset_module();

    if (ret != ERR_OK) return ret;
    ret = LineSensor_StartCalibration(LINE_SENSOR_CALIBRATION_BACKGROUND);
    if (ret != ERR_OK) return ret;
    for (sample = 0U; sample < LINE_SENSOR_CALIBRATION_SAMPLE_COUNT; sample++) {
        ret = LineSensor_ProcessRaw(k_background, sequence++);
        if ((ret != ERR_OK) && (ret != ERR_BUSY)) return ret;
    }
    ret = LineSensor_GetCalibration(&calibration);
    if ((ret != ERR_OK) || (calibration.background[0] != 3000U)) return ERR_FAULT;
    ret = LineSensor_StartCalibration(LINE_SENSOR_CALIBRATION_LINE);
    if (ret != ERR_OK) return ret;
    for (sample = 0U; sample < LINE_SENSOR_CALIBRATION_SAMPLE_COUNT; sample++) {
        ret = LineSensor_ProcessRaw(k_line, sequence++);
        if ((ret != ERR_OK) && (ret != ERR_BUSY)) return ret;
    }
    ret = LineSensor_GetCalibrationState(&state, &sample_count);
    if ((ret != ERR_OK) || (state != LINE_SENSOR_CAL_STATE_READY) ||
        (sample_count != LINE_SENSOR_CALIBRATION_SAMPLE_COUNT)) return ERR_FAULT;
    return ERR_OK;
}

int Test_LineSensor_RunAll(void)
{
    int ret = test_entry_checks();
    if (ret == ERR_OK) ret = test_position_status();
    if (ret == ERR_OK) ret = test_polarity_and_clamp();
    if (ret == ERR_OK) ret = test_hysteresis();
    if (ret == ERR_OK) ret = test_channel_order();
    if (ret == ERR_OK) ret = test_normalized_filtered_error();
    if (ret == ERR_OK) ret = test_invalid_ranges();
    if (ret == ERR_OK) ret = test_calibration_state_machine();
    (void)LineSensor_DeInit();
    return ret;
}

#endif /* INCLUDE_TESTS */
