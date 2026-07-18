/**
 * @file  test_gimbal_target.c
 * @brief Timestamp and inertial vision target propagation tests
 */

#ifdef INCLUDE_TESTS

#include "test_gimbal_target.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include "App/app_gimbal_target.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "Module/attitude.h"

#define TEST_TARGET_DT_S                0.002f
#define TEST_TARGET_CALIBRATION_SAMPLES 2500U
#define TEST_TARGET_PI                  3.14159265358979323846f
#define TEST_TARGET_SQRT_HALF           0.70710678118654752440f

/** @brief Calibrate at an arbitrary timestamp so wrap behavior is deterministic. */
static int calibrate_attitude(uint32_t final_timestamp_ms)
{
    Attitude_Sample_t sample = {
        .accel_mg = {0.0f, 0.0f, 1000.0f},
        .gyro_dps = {0.25f, -0.18f, 0.35f},
        .temperature_c = 25.0f, .dt_s = TEST_TARGET_DT_S,
    };
    uint32_t first_timestamp_ms = final_timestamp_ms -
        ((TEST_TARGET_CALIBRATION_SAMPLES - 1U) * 2U);
    uint16_t index;
    int ret = Attitude_SetMotionExpected(false);

    for (index = 0U; (ret == ERR_OK) &&
         (index < TEST_TARGET_CALIBRATION_SAMPLES); index++) {
        sample.sequence = (uint32_t)index + 1U;
        sample.timestamp_ms = first_timestamp_ms + ((uint32_t)index * 2U);
        ret = Attitude_Update(&sample);
    }
    if (ret != ERR_OK) return ret;
    return Attitude_SetMotionExpected(true);
}

/** @brief Install a known body-Z to camera-Y mounting for golden vectors. */
static int initialize_target(uint32_t calibration_timestamp_ms)
{
    AppGimbal_Calibration_t calibration = {
        .body_to_camera = {TEST_TARGET_SQRT_HALF, -TEST_TARGET_SQRT_HALF,
                           0.0f, 0.0f},
        .focal_length_x_px = 500.0f,
        .focal_length_y_px = 500.0f,
        .image_y_sign = 1,
        .valid = true,
    };
    int ret = Attitude_Init();

    if (ret != ERR_OK) return ret;
    ret = calibrate_attitude(calibration_timestamp_ms);
    if (ret != ERR_OK) return ret;
    ret = AppGimbalTarget_Init();
    if (ret != ERR_OK) return ret;
    return AppGimbalTarget_TestSetCalibration(&calibration);
}

/** @brief Feed constant body yaw while keeping production bias/scale semantics. */
static int feed_yaw(uint32_t first_timestamp_ms, uint32_t first_sequence,
                    uint16_t sample_count, float rate_dps)
{
    Attitude_Sample_t sample = {
        .accel_mg = {0.0f, 0.0f, 1000.0f},
        .gyro_dps = {0.25f, -0.18f,
                     0.35f + (rate_dps / ATTITUDE_GYRO_SCALE_Z)},
        .temperature_c = 25.0f, .dt_s = TEST_TARGET_DT_S,
        .timestamp_ms = first_timestamp_ms, .sequence = first_sequence,
    };
    uint16_t index;
    int ret = ERR_OK;

    for (index = 0U; (ret == ERR_OK) && (index < sample_count); index++) {
        ret = Attitude_Update(&sample);
        sample.timestamp_ms += 2U;
        sample.sequence++;
    }
    return ret;
}

static int expect_near(float actual, float expected, float tolerance)
{
    if (!isfinite(actual) || !isfinite(expected) || !isfinite(tolerance)) {
        return ERR_PARAM;
    }
    if (tolerance < 0.0f) return ERR_RANGE;
    return (fabsf(actual - expected) <= tolerance) ? ERR_OK : ERR_FAULT;
}

/** @brief Verify production calibration remains gated before bench data exists. */
static int test_calibration_gate(void)
{
    int ret = AppGimbalTarget_Init();

    if (ret != ERR_OK) return ret;
    if (AppGimbalTarget_SelfTest() != ERR_FAULT) return ERR_FAULT;
    return AppGimbalTarget_DeInit();
}

/** @brief Verify 20/50/100 ms center-ray compensation under body yaw. */
static int test_delay_intervals(void)
{
    static const uint8_t k_intervals_ms[] = {20U, 50U, 100U};
    AppGimbal_Snapshot_t snapshot = {
        .attitude_ready = true, .target_valid = true,
        .vision_confidence = 80U,
    };
    AppGimbal_TargetEstimate_t estimate;
    uint8_t index;
    int ret = initialize_target(5000U);

    if (ret == ERR_OK) ret = feed_yaw(5002U, 2501U, 60U, 90.0f);
    for (index = 0U; (ret == ERR_OK) && (index < 3U); index++) {
        snapshot.vision_sequence = (uint32_t)index + 1U;
        snapshot.vision_received_ms = 5120U;
        snapshot.imu_timestamp_ms = 5120U;
        snapshot.vision_source_age_ms = k_intervals_ms[index];
        ret = AppGimbalTarget_UpdateVision(&snapshot);
        if (ret == ERR_OK) ret = AppGimbalTarget_GetEstimate(&estimate);
        if (ret == ERR_OK) ret = expect_near(estimate.yaw_error_deg,
            -0.09f * (float)k_intervals_ms[index], 0.20f);
        if ((ret == ERR_OK) &&
            (fabsf(estimate.pitch_error_deg) > 0.20f)) ret = ERR_FAULT;
    }
    (void)AppGimbalTarget_DeInit();
    (void)Attitude_DeInit();
    return ret;
}

/** @brief Verify duplicate, reverse sequence, quality, and stale rejection. */
static int test_input_gates(void)
{
    AppGimbal_Snapshot_t snapshot = {
        .vision_sequence = 10U, .vision_received_ms = 5100U,
        .vision_source_age_ms = 50U, .vision_confidence = 80U,
        .imu_timestamp_ms = 5100U, .attitude_ready = true,
        .target_valid = true,
    };
    AppGimbal_TargetStatus_t status;
    int ret = initialize_target(5000U);

    if (ret == ERR_OK) ret = feed_yaw(5002U, 2501U, 50U, 30.0f);
    if (ret == ERR_OK) ret = AppGimbalTarget_UpdateVision(&snapshot);
    if ((ret == ERR_OK) &&
        (AppGimbalTarget_UpdateVision(&snapshot) != ERR_BUSY)) ret = ERR_FAULT;
    snapshot.vision_sequence = 9U;
    if ((ret == ERR_OK) &&
        (AppGimbalTarget_UpdateVision(&snapshot) != ERR_TIMING)) ret = ERR_FAULT;
    snapshot.vision_sequence = 11U;
    snapshot.vision_source_age_ms = 101U;
    if ((ret == ERR_OK) &&
        (AppGimbalTarget_UpdateVision(&snapshot) != ERR_RANGE)) ret = ERR_FAULT;
    snapshot.vision_source_age_ms = 50U;
    snapshot.vision_confidence = 49U;
    if ((ret == ERR_OK) &&
        (AppGimbalTarget_UpdateVision(&snapshot) != ERR_RANGE)) ret = ERR_FAULT;
    if (ret == ERR_OK) ret = AppGimbalTarget_GetStatus(&status);
    if ((ret == ERR_OK) && ((status.duplicate_vision_count != 1U) ||
        (status.rejected_vision_count != 3U))) ret = ERR_FAULT;
    (void)AppGimbalTarget_DeInit();
    (void)Attitude_DeInit();
    return ret;
}

/** @brief Verify uint16 sequence and uint32 timestamp wrap are both accepted. */
static int test_wrap(void)
{
    const uint32_t k_calibration_ms = UINT32_MAX - 100U;
    AppGimbal_Snapshot_t snapshot = {
        .vision_sequence = UINT16_MAX,
        .vision_received_ms = UINT32_MAX - 20U,
        .vision_source_age_ms = 20U, .vision_confidence = 80U,
        .imu_timestamp_ms = UINT32_MAX - 20U,
        .attitude_ready = true, .target_valid = true,
    };
    AppGimbal_TargetEstimate_t estimate;
    int ret = initialize_target(k_calibration_ms);

    if (ret == ERR_OK) ret = feed_yaw(UINT32_MAX - 98U, 2501U,
                                      70U, 45.0f);
    if (ret == ERR_OK) ret = AppGimbalTarget_UpdateVision(&snapshot);
    snapshot.vision_sequence = 0U;
    snapshot.vision_received_ms = 39U;
    snapshot.imu_timestamp_ms = 39U;
    snapshot.vision_source_age_ms = 50U;
    if (ret == ERR_OK) ret = AppGimbalTarget_UpdateVision(&snapshot);
    if (ret == ERR_OK) ret = AppGimbalTarget_GetEstimate(&estimate);
    if (ret == ERR_OK) ret = expect_near(estimate.yaw_error_deg,
                                         -2.25f, 0.20f);
    (void)AppGimbalTarget_DeInit();
    (void)Attitude_DeInit();
    return ret;
}

int Test_GimbalTarget_RunAll(void)
{
    int ret = test_calibration_gate();

    if (ret == ERR_OK) ret = test_delay_intervals();
    if (ret == ERR_OK) ret = test_input_gates();
    if (ret == ERR_OK) ret = test_wrap();
    return ret;
}
#endif /* INCLUDE_TESTS */
