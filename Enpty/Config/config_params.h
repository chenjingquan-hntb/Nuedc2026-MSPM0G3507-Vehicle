/**
 * @file    config_params.h
 * @brief   全局可调算法参数
 * @version 1.0
 * @date    2026-07-10
 *
 * @note    参数单位必须保留在宏名或注释中，避免隐式量纲转换。
 */

#ifndef CONFIG_PARAMS_H
#define CONFIG_PARAMS_H

/* 姿态解算输入与校准 */
#define ATTITUDE_UPDATE_PERIOD_MS           2U
#define ATTITUDE_TEMPERATURE_PERIOD_MS      1000U
#define ATTITUDE_GRAVITY_MG                 1000.0f
#define ATTITUDE_ACCEL_NORM_MIN_MG          0.000001f
#define ATTITUDE_ACCEL_FULL_WEIGHT_MG       50.0f
#define ATTITUDE_ACCEL_REJECT_MG            200.0f
#define ATTITUDE_ACCEL_AXIS_MAX_MG          30000.0f
#define ATTITUDE_GYRO_AXIS_MAX_DPS          2200.0f
#define ATTITUDE_DT_MIN_S                   0.0005f
#define ATTITUDE_DT_MAX_S                   0.0500f
#define ATTITUDE_CALIBRATION_TIME_S         5.0f
#define ATTITUDE_CALIBRATION_GYRO_MAX_DPS   30.0f
#define ATTITUDE_ACCEL_TRUST_MIN            0.8f
#define ATTITUDE_TEMPERATURE_MIN_C          (-40.0f)
#define ATTITUDE_TEMPERATURE_MAX_C          85.0f

/* 姿态融合与静止 bias 跟踪 */
#define ATTITUDE_MOTION_TIME_CONSTANT_S     0.05f
#define ATTITUDE_STATIONARY_GYRO_DPS        1.2f
#define ATTITUDE_STATIONARY_ENTER_S         0.5f
#define ATTITUDE_STATIONARY_EXIT_S          0.5f
#define ATTITUDE_STATIONARY_EXIT_LEVEL      0.2f
#define ATTITUDE_BIAS_TIME_CONSTANT_S       20.0f
#define ATTITUDE_GRAVITY_GAIN               2.5f

/* 陀螺温漂在线回归 */
#define ATTITUDE_TEMP_WINDOW_TIME_S         0.5f
#define ATTITUDE_TEMP_MIN_SPAN_C            5.0f
#define ATTITUDE_TEMP_MIN_M2_C2             20.0f
#define ATTITUDE_TEMP_MIN_OBSERVATIONS      20U
#define ATTITUDE_TEMP_SLOPE_MAX_DPS_PER_C   0.5f
#define ATTITUDE_TEMP_EXTRAPOLATION_MAX_C   2.0f

/* Ganwei 8-channel line sensor processing */
#define LINE_SENSOR_SERVICE_PERIOD_MS           1U
#define LINE_SENSOR_ADC_MAX_VALUE               4095U
#define LINE_SENSOR_NORMALIZED_MAX              1000U
#define LINE_SENSOR_LINE_ON_THRESHOLD           667U
#define LINE_SENSOR_LINE_OFF_THRESHOLD          333U
#define LINE_SENSOR_MIN_TOTAL_NORMALIZED        300U
#define LINE_SENSOR_WIDE_ACTIVE_COUNT           5U
#define LINE_SENSOR_STARTUP_SERVICE_LIMIT       10U
#define LINE_SENSOR_STALE_SERVICE_LIMIT         10U
#define LINE_SENSOR_CALIBRATION_SAMPLE_COUNT    64U
#define LINE_SENSOR_CALIBRATION_MIN_SPAN        64U
#define LINE_SENSOR_CALIBRATION_REPORT_PERIOD_MS 50U

/* 0=normal, 1=capture white background, 2=capture black line at boot. */
#define LINE_SENSOR_BOOT_CALIBRATION_TARGET     0U

/* Replace these values after on-vehicle white-background/black-line testing. */
#define LINE_SENSOR_COMPILED_CALIBRATION_VALID  0
#define LINE_SENSOR_COMPILED_BACKGROUND_VALUES \
    {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U}
#define LINE_SENSOR_COMPILED_LINE_VALUES \
    {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U}

#endif /* CONFIG_PARAMS_H */
