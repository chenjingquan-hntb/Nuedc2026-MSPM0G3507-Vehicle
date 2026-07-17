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

/* App Profile：比赛时只需修改 APP_ACTIVE_PROFILE。 */
#define APP_PROFILE_VEHICLE                 0U
#define APP_PROFILE_GIMBAL                  1U
#ifndef APP_ACTIVE_PROFILE
#define APP_ACTIVE_PROFILE                  APP_PROFILE_GIMBAL
#endif

#if ((APP_ACTIVE_PROFILE != APP_PROFILE_VEHICLE) \
     && (APP_ACTIVE_PROFILE != APP_PROFILE_GIMBAL))
#error "APP_ACTIVE_PROFILE must be VEHICLE or GIMBAL"
#endif

#define ATTITUDE_PROFILE_VEHICLE            0U
#define ATTITUDE_PROFILE_GIMBAL             1U

#if (APP_ACTIVE_PROFILE == APP_PROFILE_GIMBAL)
#define APP_CAN_ENABLED                     1U
#define APP_IMU_UART_TELEMETRY_ENABLED      0U
#define ATTITUDE_ACTIVE_PROFILE             ATTITUDE_PROFILE_GIMBAL
#else
#define APP_CAN_ENABLED                     0U
#define APP_IMU_UART_TELEMETRY_ENABLED      1U
#define ATTITUDE_ACTIVE_PROFILE             ATTITUDE_PROFILE_VEHICLE
#endif

#define DEBUG_TEXT_LOG_ENABLED              0U
#define APP_IMU_UART_TELEMETRY_PERIOD_MS    50U

#if (APP_CAN_ENABLED > 1U)
#error "APP_CAN_ENABLED must be 0 or 1"
#endif

#if (APP_IMU_UART_TELEMETRY_ENABLED > 1U)
#error "APP_IMU_UART_TELEMETRY_ENABLED must be 0 or 1"
#endif

#if (DEBUG_TEXT_LOG_ENABLED > 1U)
#error "DEBUG_TEXT_LOG_ENABLED must be 0 or 1"
#endif

#if (APP_IMU_UART_TELEMETRY_PERIOD_MS == 0U)
#error "APP_IMU_UART_TELEMETRY_PERIOD_MS must be greater than 0"
#endif

#if ((ATTITUDE_ACTIVE_PROFILE != ATTITUDE_PROFILE_VEHICLE) \
     && (ATTITUDE_ACTIVE_PROFILE != ATTITUDE_PROFILE_GIMBAL))
#error "ATTITUDE_ACTIVE_PROFILE must be VEHICLE or GIMBAL"
#endif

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

/* Offline calibration: temperature prior disabled; gyro scale is validated. */
#define ATTITUDE_TEMP_PRIOR_ENABLED                 0U
#define ATTITUDE_TEMP_PRIOR_MIN_C                   20.0f
#define ATTITUDE_TEMP_PRIOR_MAX_C                   40.0f
#define ATTITUDE_TEMP_PRIOR_SLOPE_X_DPS_PER_C       0.0f
#define ATTITUDE_TEMP_PRIOR_SLOPE_Y_DPS_PER_C       0.0f
#define ATTITUDE_TEMP_PRIOR_SLOPE_Z_DPS_PER_C       0.0f
#define ATTITUDE_GYRO_SCALE_X                       1.0f
#define ATTITUDE_GYRO_SCALE_Y                       1.0f
#define ATTITUDE_GYRO_SCALE_Z                       0.991840845f

#if (ATTITUDE_TEMP_PRIOR_ENABLED > 1U)
#error "ATTITUDE_TEMP_PRIOR_ENABLED must be 0 or 1"
#endif

/* SSD1315 OLED asynchronous service timing */
#define OLED_SERVICE_PERIOD_MS              1U
#define OLED_REFRESH_PERIOD_MS              100U
#define OLED_POWERUP_DELAY_MS               100U
#define OLED_TRANSFER_TIMEOUT_MS            50U
#define OLED_POWERUP_DELAY_TICKS \
    (OLED_POWERUP_DELAY_MS / OLED_SERVICE_PERIOD_MS)
#define OLED_TRANSFER_TIMEOUT_TICKS \
    (OLED_TRANSFER_TIMEOUT_MS / OLED_SERVICE_PERIOD_MS)

/* Classic CAN deferred interrupt service timing */
#define CAN_SERVICE_PERIOD_MS               1U

/* QD4310 dual-axis protocol and conservative bring-up limits */
#define QD4310_YAW_MOTOR_ID                  1U
#define QD4310_PITCH_MOTOR_ID                2U
#define QD4310_MOTOR_ID_MAX                  0x0FU
#define QD4310_SERVICE_PERIOD_MS             1U
#define QD4310_COMMAND_PERIOD_MS             5U
#define QD4310_FEEDBACK_STALE_MS             20U
#define QD4310_CURRENT_LIMIT_A               0.20f
#define QD4310_LOW_SPEED_LIMIT_RPM           5.0f

#if ((QD4310_YAW_MOTOR_ID > QD4310_MOTOR_ID_MAX) || \
     (QD4310_PITCH_MOTOR_ID > QD4310_MOTOR_ID_MAX))
#error "QD4310 motor IDs must be in range 0x00 through 0x0F"
#endif

#if (QD4310_YAW_MOTOR_ID == QD4310_PITCH_MOTOR_ID)
#error "QD4310 yaw and pitch motor IDs must be different"
#endif

#if ((QD4310_SERVICE_PERIOD_MS == 0U) || \
     (QD4310_COMMAND_PERIOD_MS == 0U) || \
     (QD4310_FEEDBACK_STALE_MS <= QD4310_COMMAND_PERIOD_MS))
#error "QD4310 timing configuration is invalid"
#endif

/* MaixCAM 16-byte UART vision protocol */
#define VISION_COMM_SERVICE_PERIOD_MS       1U
#define VISION_FRAME_STALE_TIMEOUT_MS       100U
#define VISION_SOURCE_AGE_MAX_MS            1000U
#define VISION_CONTROL_SOURCE_AGE_MAX_MS     100U
#define VISION_ERROR_X_ABS_MAX_PX           2048
#define VISION_ERROR_Y_ABS_MAX_PX           2048
#define VISION_SERVICE_READ_CHUNK_SIZE      32U
#define VISION_SERVICE_MAX_BYTES            64U
#define VISION_CONTROL_CONFIDENCE_MIN       50U

#if ((VISION_COMM_SERVICE_PERIOD_MS == 0U) || \
     (VISION_FRAME_STALE_TIMEOUT_MS <= VISION_COMM_SERVICE_PERIOD_MS) || \
     (VISION_SERVICE_READ_CHUNK_SIZE == 0U) || \
     (VISION_SERVICE_MAX_BYTES < VISION_SERVICE_READ_CHUNK_SIZE))
#error "Vision communication timing or read limits are invalid"
#endif

#if ((VISION_ERROR_X_ABS_MAX_PX <= 0) || \
     (VISION_ERROR_Y_ABS_MAX_PX <= 0) || \
     (VISION_CONTROL_CONFIDENCE_MIN > 100U) || \
     (VISION_CONTROL_SOURCE_AGE_MAX_MS > VISION_SOURCE_AGE_MAX_MS))
#error "Vision range or confidence limits are invalid"
#endif

/* Cooperative runtime health deadlines */
#define APP_HEALTH_SERVICE_PERIOD_MS        10U
#define APP_HEALTH_STARTUP_GRACE_MS         100U
#define APP_HEALTH_IMU_TIMEOUT_MS           10U
#define APP_HEALTH_LINE_TIMEOUT_MS          10U
#define APP_HEALTH_SCHEDULER_TIMEOUT_MS     20U
#define APP_HEALTH_UART_TIMEOUT_MS          100U
#define APP_HEALTH_CAN_TIMEOUT_MS           20U
#define APP_HEALTH_YAW_MOTOR_TIMEOUT_MS     QD4310_FEEDBACK_STALE_MS
#define APP_HEALTH_PITCH_MOTOR_TIMEOUT_MS   QD4310_FEEDBACK_STALE_MS
#define APP_HEALTH_VISION_TIMEOUT_MS        VISION_FRAME_STALE_TIMEOUT_MS

/* Ganwei 8-channel line sensor processing */
#define LINE_SENSOR_SERVICE_PERIOD_MS           1U
#define LINE_SENSOR_ADC_MAX_VALUE               4095U
#define LINE_SENSOR_NORMALIZED_MAX              1000U
#define LINE_SENSOR_LINE_ON_THRESHOLD           667U
#define LINE_SENSOR_LINE_OFF_THRESHOLD          333U
#define LINE_SENSOR_MIN_TOTAL_NORMALIZED        300U
#define LINE_SENSOR_WIDE_ACTIVE_COUNT           5U
#define LINE_SENSOR_STARTUP_TIMEOUT_MS          10U
#define LINE_SENSOR_STALE_TIMEOUT_MS            10U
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
