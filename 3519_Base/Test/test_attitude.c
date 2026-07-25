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
#define TEST_ATTITUDE_PI                    3.14159265358979323846f
#define TEST_ATTITUDE_RAD_TO_DEG            (180.0f / TEST_ATTITUDE_PI)

/** @brief 运行确定性静止校准，避免测试依赖真实 IMU�?*/
static int calibrate_attitude_at(uint32_t final_timestamp_ms)
{
    Attitude_Sample_t sample = {
        .accel_mg = {0.0f, 0.0f, 1000.0f},
        .gyro_dps = {0.25f, -0.18f, 0.35f},
        .temperature_c = 25.0f,
        .dt_s = TEST_ATTITUDE_DT_S,
    };
    uint32_t first_timestamp_ms = final_timestamp_ms -
        ((TEST_ATTITUDE_CALIBRATION_SAMPLES - 1U) * 2U);
    uint16_t index;
    int ret = Attitude_SetMotionExpected(false);

    if (ret != ERR_OK) return ret;
    for (index = 0U; index < TEST_ATTITUDE_CALIBRATION_SAMPLES; index++) {
        sample.sequence = (uint32_t)index + 1U;
        sample.timestamp_ms = first_timestamp_ms + ((uint32_t)index * 2U);
        ret = Attitude_Update(&sample);
        if (ret != ERR_OK) return ret;
    }
    return ERR_OK;
}

static int calibrate_attitude(void)
{
    return calibrate_attitude_at(5000U);
}

/** @brief Verify drive calibration waits for an explicit stationary gate. */
static int test_calibration_motion_gate(void)
{
#if (ATTITUDE_ACTIVE_PROFILE == ATTITUDE_PROFILE_DRIVE_DUAL)
    Attitude_Sample_t sample = {
        .accel_mg = {0.0f, 0.0f, 1000.0f},
        .gyro_dps = {0.25f, -0.18f, 0.35f},
        .temperature_c = 25.0f,
        .dt_s = TEST_ATTITUDE_DT_S,
        .timestamp_ms = 5002U,
        .sequence = 2501U,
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

/** @brief 比较浮点结果，容差仅覆盖单精度舍入�?*/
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

/** @brief 比较�?Z 轴相对旋转，符号同时验证坐标变换方向�?*/
static int expect_z_rotation(const Attitude_Quaternion_t *rotation,
                             float expected_deg, float tolerance_deg)
{
    float rotation_deg;

    if (rotation == NULL) return ERR_PARAM;
    rotation_deg = 2.0f * atan2f(rotation->z, rotation->w) *
                   TEST_ATTITUDE_RAD_TO_DEG;
    return expect_near(rotation_deg, expected_deg, tolerance_deg);
}

static int expect_quaternion_error(const Attitude_Quaternion_t *actual,
                                   const Attitude_Quaternion_t *expected,
                                   float tolerance_deg)
{
    float dot;
    float error_deg;

    if ((actual == NULL) || (expected == NULL)) return ERR_PARAM;
    dot = fabsf((actual->w * expected->w) + (actual->x * expected->x) +
                (actual->y * expected->y) + (actual->z * expected->z));
    dot = fmaxf(-1.0f, fminf(1.0f, dot));
    error_deg = 2.0f * acosf(dot) * TEST_ATTITUDE_RAD_TO_DEG;
    return (error_deg <= tolerance_deg) ? ERR_OK : ERR_FAULT;
}

static int initialize_history_test(uint32_t calibration_timestamp_ms)
{
    int ret = Attitude_Init();

    if (ret != ERR_OK) return ret;
    ret = calibrate_attitude_at(calibration_timestamp_ms);
    if (ret != ERR_OK) return ret;
    return Attitude_SetMotionExpected(true);
}

static int feed_history_samples(Attitude_Sample_t *sample,
                                uint16_t sample_count)
{
    uint16_t index;
    int ret;

    if (sample == NULL) return ERR_PARAM;
    for (index = 0U; index < sample_count; index++) {
        ret = Attitude_Update(sample);
        if (ret != ERR_OK) return ret;
        sample->sequence++;
        sample->timestamp_ms += 2U;
    }
    return ERR_OK;
}

/** @brief 验证未初始化和空指针入口不会泄漏无效状态�?*/
static int test_entry_checks(void)
{
    Attitude_Vector_t angular_rate;

    (void)Attitude_DeInit();
    if (Attitude_SetMotionExpected(false) != ERR_NOT_INIT) return ERR_FAULT;
    if (Attitude_GetAngularRate(NULL) != ERR_PARAM) return ERR_FAULT;
    if (Attitude_GetAngularRate(&angular_rate) != ERR_NOT_INIT) return ERR_FAULT;
    if (Attitude_GetRelativeRotation(0U, 1U, NULL) != ERR_PARAM) {
        return ERR_FAULT;
    }
    return ERR_OK;
}

/** @brief 验证编译 Profile 和运动提示状态与选择宏一致�?*/
static int test_profile_status(void)
{
    Attitude_Status_t status;
    bool expected_default = false;
    int ret = Attitude_Init();

    if (ret != ERR_OK) return ret;
#if (ATTITUDE_ACTIVE_PROFILE == ATTITUDE_PROFILE_DRIVE_DUAL)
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

/** @brief 验证 bias/scale 修正后的角速度接口输出�?*/
static int test_corrected_rate(void)
{
    Attitude_Vector_t angular_rate;
    Attitude_Sample_t sample = {
        .accel_mg = {0.0f, 0.0f, 1000.0f},
        .gyro_dps = {1.25f, 1.82f,
                     0.35f + (3.0f / ATTITUDE_GYRO_SCALE_Z)},
        .temperature_c = 25.0f,
        .dt_s = TEST_ATTITUDE_DT_S,
        .timestamp_ms = 5002U,
        .sequence = 2501U,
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

/** @brief 验证 20/50/100 ms、插值、窗口和时间方向�?*/
static int test_relative_rotation_steady(void)
{
#if (ATTITUDE_ACTIVE_PROFILE == ATTITUDE_PROFILE_DRIVE_DUAL)
    static const uint8_t k_intervals_ms[] = {20U, 50U, 100U};
    Attitude_Sample_t sample = {
        .accel_mg = {0.0f, 0.0f, 1000.0f},
        .gyro_dps = {0.25f, -0.18f,
                     0.35f + (90.0f / ATTITUDE_GYRO_SCALE_Z)},
        .temperature_c = 25.0f, .dt_s = TEST_ATTITUDE_DT_S,
        .timestamp_ms = 5002U, .sequence = 2501U,
    };
    Attitude_Quaternion_t rotation;
    uint8_t index;
    int ret = initialize_history_test(5000U);

    if (ret != ERR_OK) return ret;
    ret = feed_history_samples(&sample, 60U);
    for (index = 0U; (ret == ERR_OK) && (index < 3U); index++) {
        ret = Attitude_GetRelativeRotation(5120U - k_intervals_ms[index],
                                           5120U, &rotation);
        if (ret == ERR_OK) ret = expect_z_rotation(&rotation,
            -0.09f * (float)k_intervals_ms[index], 0.05f);
    }
    if (ret == ERR_OK) ret = Attitude_GetRelativeRotation(5021U, 5119U,
                                                           &rotation);
    if (ret == ERR_OK) ret = expect_z_rotation(&rotation, -8.82f, 0.05f);
    if ((ret == ERR_OK) && (Attitude_GetRelativeRotation(5120U, 5020U,
        &rotation) != ERR_RANGE)) ret = ERR_FAULT;
    if ((ret == ERR_OK) && (Attitude_GetRelativeRotation(4998U, 5118U,
        &rotation) != ERR_RANGE)) ret = ERR_FAULT;
    (void)Attitude_DeInit();
    return ret;
#else
    return ERR_OK;
#endif
}

/** @brief 验证样本跳号会清空旧历史并拒绝跨断点查询�?*/
static int test_relative_rotation_discontinuity(void)
{
#if (ATTITUDE_ACTIVE_PROFILE == ATTITUDE_PROFILE_DRIVE_DUAL)
    Attitude_Sample_t sample = {
        .accel_mg = {0.0f, 0.0f, 1000.0f},
        .gyro_dps = {0.25f, -0.18f, 10.0f},
        .temperature_c = 25.0f, .dt_s = TEST_ATTITUDE_DT_S,
        .timestamp_ms = 5002U, .sequence = 2501U,
    };
    Attitude_Quaternion_t rotation;
    int ret = initialize_history_test(5000U);

    if (ret != ERR_OK) return ret;
    ret = feed_history_samples(&sample, 10U);
    sample.sequence++;
    sample.timestamp_ms += 2U;
    if ((ret == ERR_OK) && (Attitude_Update(&sample) != ERR_TIMING)) {
        ret = ERR_FAULT;
    }
    if ((ret == ERR_OK) && (Attitude_GetRelativeRotation(5010U, 5024U,
        &rotation) != ERR_TIMING)) ret = ERR_FAULT;
    (void)Attitude_DeInit();
    if (ret != ERR_OK) return ret;
    sample.sequence = 2501U;
    sample.timestamp_ms = 5002U;
    ret = initialize_history_test(5000U);
    if (ret == ERR_OK) ret = feed_history_samples(&sample, 5U);
    sample.timestamp_ms += 20U;
    if ((ret == ERR_OK) && (Attitude_Update(&sample) != ERR_TIMING)) {
        ret = ERR_FAULT;
    }
    if ((ret == ERR_OK) && (Attitude_GetRelativeRotation(5004U, 5032U,
        &rotation) != ERR_TIMING)) ret = ERR_FAULT;
    (void)Attitude_DeInit();
    return ret;
#else
    return ERR_OK;
#endif
}

/** @brief 验证 uint32 毫秒回绕不改变相对旋转查询�?*/
static int test_relative_rotation_wrap(void)
{
#if (ATTITUDE_ACTIVE_PROFILE == ATTITUDE_PROFILE_DRIVE_DUAL)
    const uint32_t k_calibration_ms = UINT32_MAX - 40U;
    Attitude_Sample_t sample = {
        .accel_mg = {0.0f, 0.0f, 1000.0f},
        .gyro_dps = {0.25f, -0.18f,
                     0.35f + (90.0f / ATTITUDE_GYRO_SCALE_Z)},
        .temperature_c = 25.0f, .dt_s = TEST_ATTITUDE_DT_S,
        .timestamp_ms = UINT32_MAX - 38U, .sequence = 2501U,
    };
    Attitude_Quaternion_t rotation;
    int ret = initialize_history_test(k_calibration_ms);

    if (ret != ERR_OK) return ret;
    ret = feed_history_samples(&sample, 60U);
    if (ret == ERR_OK) ret = Attitude_GetRelativeRotation(
        UINT32_MAX - 20U, 39U, &rotation);
    if (ret == ERR_OK) ret = expect_z_rotation(&rotation, -5.4f, 0.05f);
    (void)Attitude_DeInit();
    return ret;
#else
    return ERR_OK;
#endif
}

/** @brief 验证 50 ms 线性角加速采用梯形积分�?*/
static int test_relative_rotation_acceleration(void)
{
#if (ATTITUDE_ACTIVE_PROFILE == ATTITUDE_PROFILE_DRIVE_DUAL)
    const float k_acceleration_dps2 = 4000.0f;
    Attitude_Sample_t sample = {
        .accel_mg = {0.0f, 0.0f, 1000.0f},
        .gyro_dps = {0.25f, -0.18f, 0.35f},
        .temperature_c = 25.0f, .dt_s = TEST_ATTITUDE_DT_S,
        .timestamp_ms = 5002U, .sequence = 2501U,
    };
    Attitude_Quaternion_t rotation;
    uint8_t index;
    int ret = initialize_history_test(5000U);

    for (index = 1U; (ret == ERR_OK) && (index <= 25U); index++) {
        sample.gyro_dps.z = 0.35f + (k_acceleration_dps2 *
            ((float)index * TEST_ATTITUDE_DT_S) / ATTITUDE_GYRO_SCALE_Z);
        ret = Attitude_Update(&sample);
        sample.sequence++;
        sample.timestamp_ms += 2U;
    }
    if (ret == ERR_OK) ret = Attitude_GetRelativeRotation(5000U, 5050U,
                                                           &rotation);
    if (ret == ERR_OK) ret = expect_z_rotation(&rotation, -5.0f, 0.10f);
    (void)Attitude_DeInit();
    return ret;
#else
    return ERR_OK;
#endif
}

/** @brief 验证正负角速度对称换向不会留下虚假角增量�?*/
static int test_relative_rotation_reversal(void)
{
#if (ATTITUDE_ACTIVE_PROFILE == ATTITUDE_PROFILE_DRIVE_DUAL)
    Attitude_Sample_t sample = {
        .accel_mg = {0.0f, 0.0f, 1000.0f},
        .gyro_dps = {0.25f, -0.18f, 0.35f},
        .temperature_c = 25.0f, .dt_s = TEST_ATTITUDE_DT_S,
        .timestamp_ms = 5002U, .sequence = 2501U,
    };
    Attitude_Quaternion_t rotation;
    float time_s;
    uint8_t index;
    int ret = initialize_history_test(5000U);

    for (index = 1U; (ret == ERR_OK) && (index <= 25U); index++) {
        time_s = (float)index * TEST_ATTITUDE_DT_S;
        sample.gyro_dps.z = 0.35f + (200.0f * sinf(
            2.0f * TEST_ATTITUDE_PI * time_s / 0.05f) /
            ATTITUDE_GYRO_SCALE_Z);
        ret = Attitude_Update(&sample);
        sample.sequence++;
        sample.timestamp_ms += 2U;
    }
    if (ret == ERR_OK) ret = Attitude_GetRelativeRotation(5000U, 5050U,
                                                           &rotation);
    if (ret == ERR_OK) ret = expect_z_rotation(&rotation, 0.0f, 0.10f);
    (void)Attitude_DeInit();
    return ret;
#else
    return ERR_OK;
#endif
}

/** @brief 验证 body 三轴组合角速度的四元数合成顺序�?*/
static int test_relative_rotation_combined_axes(void)
{
#if (ATTITUDE_ACTIVE_PROFILE == ATTITUDE_PROFILE_DRIVE_DUAL)
    const float k_rate_norm_dps = 80.7774721f;
    const float k_half_angle_rad = 0.5f * k_rate_norm_dps * 0.08f *
                                   TEST_ATTITUDE_PI / 180.0f;
    const float k_sine = sinf(k_half_angle_rad);
    Attitude_Sample_t sample = {
        .accel_mg = {0.0f, 0.0f, 1000.0f},
        .gyro_dps = {0.25f + (30.0f / ATTITUDE_GYRO_SCALE_X),
                     -0.18f + (45.0f / ATTITUDE_GYRO_SCALE_Y),
                     0.35f + (60.0f / ATTITUDE_GYRO_SCALE_Z)},
        .temperature_c = 25.0f, .dt_s = TEST_ATTITUDE_DT_S,
        .timestamp_ms = 5002U, .sequence = 2501U,
    };
    Attitude_Quaternion_t expected = {
        cosf(k_half_angle_rad), -(30.0f / k_rate_norm_dps) * k_sine,
        -(45.0f / k_rate_norm_dps) * k_sine,
        -(60.0f / k_rate_norm_dps) * k_sine,
    };
    Attitude_Quaternion_t rotation;
    int ret = initialize_history_test(5000U);

    if (ret == ERR_OK) ret = feed_history_samples(&sample, 50U);
    if (ret == ERR_OK) ret = Attitude_GetRelativeRotation(5020U, 5100U,
                                                           &rotation);
    if (ret == ERR_OK) ret = expect_quaternion_error(&rotation, &expected,
                                                      0.15f);
    (void)Attitude_DeInit();
    return ret;
#else
    return ERR_OK;
#endif
}

/** @brief 验证云台低速微动不会被静止约束吞掉�?*/
static int test_drive_slow_motion(void)
{
#if (ATTITUDE_ACTIVE_PROFILE == ATTITUDE_PROFILE_DRIVE_DUAL)
    Attitude_Sample_t sample = {
        .accel_mg = {0.0f, 0.0f, 1000.0f},
        .gyro_dps = {0.25f, -0.18f,
                     0.35f + (0.5f / ATTITUDE_GYRO_SCALE_Z)},
        .temperature_c = 25.0f,
        .dt_s = TEST_ATTITUDE_DT_S,
        .timestamp_ms = 5002U,
        .sequence = 2501U,
    };
    Attitude_Status_t status;
    Attitude_Euler_t euler;
    uint16_t index;
    int ret = Attitude_Init();

    if (ret != ERR_OK) return ret;
    ret = calibrate_attitude();
    if (ret != ERR_OK) return ret;
    ret = Attitude_SetMotionExpected(true);
    if (ret != ERR_OK) return ret;
    for (index = 0U; index < TEST_ATTITUDE_MOTION_SAMPLES; index++) {
        ret = Attitude_Update(&sample);
        if (ret != ERR_OK) return ret;
        sample.sequence++;
        sample.timestamp_ms += 2U;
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

/** @brief 顺序执行姿�?Profile 的确定性测试�?*/
int Test_Attitude_RunAll(void)
{
    int ret = test_entry_checks();

    if (ret == ERR_OK) ret = test_profile_status();
    if (ret == ERR_OK) ret = test_calibration_motion_gate();
    if (ret == ERR_OK) ret = test_corrected_rate();
    if (ret == ERR_OK) ret = test_drive_slow_motion();
    if (ret == ERR_OK) ret = test_relative_rotation_steady();
    if (ret == ERR_OK) ret = test_relative_rotation_discontinuity();
    if (ret == ERR_OK) ret = test_relative_rotation_wrap();
    if (ret == ERR_OK) ret = test_relative_rotation_acceleration();
    if (ret == ERR_OK) ret = test_relative_rotation_reversal();
    if (ret == ERR_OK) ret = test_relative_rotation_combined_axes();
    return ret;
}

#endif /* INCLUDE_TESTS */
