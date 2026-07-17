/**
 * @file  test_attitude.c
 * @brief BMI088 attitude Profile and corrected-rate tests
 */

#ifdef INCLUDE_TESTS

#include "test_attitude.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "Module/attitude.h"

#define TEST_ATTITUDE_DT_S                 0.002f
#define TEST_ATTITUDE_CALIBRATION_SAMPLES  2500U
#define TEST_ATTITUDE_MOTION_SAMPLES       2000U
#define TEST_ATTITUDE_TOLERANCE             0.0001f

/** @brief 运行确定性静止校准，避免测试依赖真实 IMU。 */
static int calibrate_attitude(void)
{
    Attitude_Sample_t sample = {
        .accel_mg = {0.0f, 0.0f, 1000.0f},
        .gyro_dps = {0.25f, -0.18f, 0.35f},
        .temperature_c = 25.0f,
        .dt_s = TEST_ATTITUDE_DT_S,
    };
    uint16_t index;
    int ret = Attitude_SetMotionExpected(false);

    if (ret != ERR_OK) return ret;
    for (index = 0U; index < TEST_ATTITUDE_CALIBRATION_SAMPLES; index++) {
        ret = Attitude_Update(&sample);
        if (ret != ERR_OK) return ret;
    }
    return ERR_OK;
}

/** @brief Verify gimbal calibration waits for an explicit stationary gate. */
static int test_calibration_motion_gate(void)
{
#if (ATTITUDE_ACTIVE_PROFILE == ATTITUDE_PROFILE_GIMBAL)
    Attitude_Sample_t sample = {
        .accel_mg = {0.0f, 0.0f, 1000.0f},
        .gyro_dps = {0.25f, -0.18f, 0.35f},
        .temperature_c = 25.0f,
        .dt_s = TEST_ATTITUDE_DT_S,
    };
    Attitude_Status_t status;
    uint16_t index;
    int ret = Attitude_Init();

    if (ret != ERR_OK) return ret;
    for (index = 0U; index < TEST_ATTITUDE_CALIBRATION_SAMPLES; index++) {
        ret = Attitude_Update(&sample);
        if (ret != ERR_OK) return ret;
    }
    ret = Attitude_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    if (status.ready || (status.calibration_progress != 0.0f)) return ERR_FAULT;
    ret = calibrate_attitude();
    if (ret != ERR_OK) return ret;
    ret = Attitude_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    (void)Attitude_DeInit();
    return status.ready ? ERR_OK : ERR_FAULT;
#else
    return ERR_OK;
#endif
}

/** @brief 比较浮点结果，容差仅覆盖单精度舍入。 */
static int expect_near(float actual, float expected, float tolerance)
{
    if (!isfinite(actual) || !isfinite(expected) || !isfinite(tolerance)) {
        return ERR_PARAM;
    }
    if (tolerance < 0.0f) {
        return ERR_RANGE;
    }
    return (fabsf(actual - expected) <= tolerance) ? ERR_OK : ERR_FAULT;
}

/** @brief 验证未初始化和空指针入口不会泄漏无效状态。 */
static int test_entry_checks(void)
{
    Attitude_Vector_t angular_rate;

    (void)Attitude_DeInit();
    if (Attitude_SetMotionExpected(false) != ERR_NOT_INIT) return ERR_FAULT;
    if (Attitude_GetAngularRate(NULL) != ERR_PARAM) return ERR_FAULT;
    if (Attitude_GetAngularRate(&angular_rate) != ERR_NOT_INIT) return ERR_FAULT;
    return ERR_OK;
}

/** @brief 验证编译 Profile 和运动提示状态与选择宏一致。 */
static int test_profile_status(void)
{
    Attitude_Status_t status;
    bool expected_default = false;
    int ret = Attitude_Init();

    if (ret != ERR_OK) return ret;
#if (ATTITUDE_ACTIVE_PROFILE == ATTITUDE_PROFILE_GIMBAL)
    expected_default = true;
#endif
    ret = Attitude_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    if ((status.active_profile != ATTITUDE_ACTIVE_PROFILE)
        || (status.motion_expected != expected_default)) return ERR_FAULT;
    ret = Attitude_SetMotionExpected(!expected_default);
    if (ret != ERR_OK) return ret;
    ret = Attitude_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    if (status.motion_expected == expected_default) return ERR_FAULT;
    return Attitude_DeInit();
}

/** @brief 验证 bias/scale 修正后的角速度接口输出。 */
static int test_corrected_rate(void)
{
    Attitude_Vector_t angular_rate;
    Attitude_Sample_t sample = {
        .accel_mg = {0.0f, 0.0f, 1000.0f},
        .gyro_dps = {1.25f, 1.82f,
                     0.35f + (3.0f / ATTITUDE_GYRO_SCALE_Z)},
        .temperature_c = 25.0f,
        .dt_s = TEST_ATTITUDE_DT_S,
    };
    int ret = Attitude_Init();

    if (ret != ERR_OK) return ret;
    ret = calibrate_attitude();
    if (ret != ERR_OK) return ret;
    ret = Attitude_Update(&sample);
    if (ret != ERR_OK) return ret;
    ret = Attitude_GetAngularRate(&angular_rate);
    if (ret != ERR_OK) return ret;
    ret = expect_near(angular_rate.x, 1.0f, TEST_ATTITUDE_TOLERANCE);
    if (ret == ERR_OK) ret = expect_near(angular_rate.y, 2.0f,
                                         TEST_ATTITUDE_TOLERANCE);
    if (ret == ERR_OK) ret = expect_near(angular_rate.z, 3.0f,
                                         TEST_ATTITUDE_TOLERANCE);
    (void)Attitude_DeInit();
    return ret;
}

/** @brief 验证云台低速微动不会被静止约束吞掉。 */
static int test_gimbal_slow_motion(void)
{
#if (ATTITUDE_ACTIVE_PROFILE == ATTITUDE_PROFILE_GIMBAL)
    Attitude_Sample_t sample = {
        .accel_mg = {0.0f, 0.0f, 1000.0f},
        .gyro_dps = {0.25f, -0.18f,
                     0.35f + (0.5f / ATTITUDE_GYRO_SCALE_Z)},
        .temperature_c = 25.0f,
        .dt_s = TEST_ATTITUDE_DT_S,
    };
    Attitude_Status_t status;
    Attitude_Euler_t euler;
    uint16_t index;
    int ret = Attitude_Init();

    if (ret != ERR_OK) return ret;
    ret = calibrate_attitude();
    if (ret != ERR_OK) return ret;
    for (index = 0U; index < TEST_ATTITUDE_MOTION_SAMPLES; index++) {
        ret = Attitude_Update(&sample);
        if (ret != ERR_OK) return ret;
    }
    ret = Attitude_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    ret = Attitude_GetEuler(&euler);
    if (ret != ERR_OK) return ret;
    if (status.stationary) return ERR_FAULT;
    ret = expect_near(euler.yaw_deg, 2.0f, 0.05f);
    (void)Attitude_DeInit();
    return ret;
#else
    return ERR_OK;
#endif
}

/** @brief 顺序执行姿态 Profile 的确定性测试。 */
int Test_Attitude_RunAll(void)
{
    int ret = test_entry_checks();

    if (ret == ERR_OK) ret = test_profile_status();
    if (ret == ERR_OK) ret = test_calibration_motion_gate();
    if (ret == ERR_OK) ret = test_corrected_rate();
    if (ret == ERR_OK) ret = test_gimbal_slow_motion();
    return ret;
}

#endif /* INCLUDE_TESTS */
