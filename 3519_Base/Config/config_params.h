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
#define APP_PROFILE_DRIVE                   0U
#define APP_PROFILE_DRIVE_DUAL              1U
#ifndef APP_ACTIVE_PROFILE
#define APP_ACTIVE_PROFILE                  APP_PROFILE_DRIVE
#endif

#if ((APP_ACTIVE_PROFILE != APP_PROFILE_DRIVE) \
     && (APP_ACTIVE_PROFILE != APP_PROFILE_DRIVE_DUAL))
#error "APP_ACTIVE_PROFILE must be DRIVE or DRIVE_DUAL"
#endif

#define ATTITUDE_PROFILE_DRIVE              0U
#define ATTITUDE_PROFILE_DRIVE_DUAL         1U

#if (APP_ACTIVE_PROFILE == APP_PROFILE_DRIVE_DUAL)
#define APP_CAN_ENABLED                     1U
#define APP_VEHICLE_STATUS_TELEMETRY_ENABLED 0U
#define ATTITUDE_ACTIVE_PROFILE             ATTITUDE_PROFILE_DRIVE_DUAL
#else
#define APP_CAN_ENABLED                     0U
#define APP_VEHICLE_STATUS_TELEMETRY_ENABLED 1U
#define ATTITUDE_ACTIVE_PROFILE             ATTITUDE_PROFILE_DRIVE
#endif

#define DEBUG_TEXT_LOG_ENABLED              0U
#define APP_VEHICLE_STATUS_TELEMETRY_PERIOD_MS 50U
#define APP_DRIVE_ENCODER_DEBUG_ENABLED       1U
#define APP_DRIVE_ENCODER_DEBUG_PERIOD_MS     50U
#define ENCODER_SERVICE_PERIOD_MS                1U

/* Dual wheel encoder-speed loop; speed is encoder counts per second. */
#define MOTOR_SPEED_CONTROL_PERIOD_MS               10U
#define MOTOR_SPEED_COMMAND_TIMEOUT_MS             100U
#define MOTOR_SPEED_ENCODER_TIMEOUT_MS              30U
#define MOTOR_SPEED_ENCODER_STARTUP_GRACE_MS        50U
#define MOTOR_SPEED_TARGET_MAX_COUNTS_PER_S       20000
#define MOTOR_SPEED_TARGET_RAMP_COUNTS_PER_S2    100000
#define MOTOR_SPEED_OUTPUT_MAX_PERMYRIAD           6000
#define MOTOR_SPEED_INTEGRAL_LIMIT_PERMYRIAD       5000
#define MOTOR_SPEED_KP_Q10                          410
#define MOTOR_SPEED_KI_Q10_PER_S                   1024
#define MOTOR_SPEED_FILTER_ALPHA_Q15              8192
#define MOTOR_SPEED_ZERO_SPEED_THRESHOLD_CPS         20
#define MOTOR_SPEED_REVERSAL_THRESHOLD_CPS           100

#if ((MOTOR_SPEED_CONTROL_PERIOD_MS == 0U) || \
     (MOTOR_SPEED_COMMAND_TIMEOUT_MS <= MOTOR_SPEED_CONTROL_PERIOD_MS) || \
     (MOTOR_SPEED_ENCODER_TIMEOUT_MS <= MOTOR_SPEED_CONTROL_PERIOD_MS) || \
     (MOTOR_SPEED_ENCODER_STARTUP_GRACE_MS < MOTOR_SPEED_CONTROL_PERIOD_MS))
#error "Motor speed-loop timing configuration is invalid"
#endif

#if ((MOTOR_SPEED_TARGET_MAX_COUNTS_PER_S <= 0) || \
     (MOTOR_SPEED_TARGET_RAMP_COUNTS_PER_S2 <= 0) || \
     (MOTOR_SPEED_OUTPUT_MAX_PERMYRIAD <= 0) || \
     (MOTOR_SPEED_OUTPUT_MAX_PERMYRIAD > 10000) || \
     (MOTOR_SPEED_INTEGRAL_LIMIT_PERMYRIAD < 0) || \
     (MOTOR_SPEED_INTEGRAL_LIMIT_PERMYRIAD > \
      MOTOR_SPEED_OUTPUT_MAX_PERMYRIAD))
#error "Motor speed-loop target or output limits are invalid"
#endif

#if ((MOTOR_SPEED_KP_Q10 < 0) || (MOTOR_SPEED_KI_Q10_PER_S < 0) || \
     (MOTOR_SPEED_FILTER_ALPHA_Q15 < 0) || \
     (MOTOR_SPEED_FILTER_ALPHA_Q15 > 32768) || \
     (MOTOR_SPEED_ZERO_SPEED_THRESHOLD_CPS < 0) || \
     (MOTOR_SPEED_REVERSAL_THRESHOLD_CPS <= \
      MOTOR_SPEED_ZERO_SPEED_THRESHOLD_CPS))
#error "Motor speed-loop gain or safety thresholds are invalid"
#endif


#if (APP_CAN_ENABLED > 1U)
#error "APP_CAN_ENABLED must be 0 or 1"
#endif

#if (APP_VEHICLE_STATUS_TELEMETRY_ENABLED > 1U)
#error "APP_VEHICLE_STATUS_TELEMETRY_ENABLED must be 0 or 1"
#endif

#if (DEBUG_TEXT_LOG_ENABLED > 1U)
#error "DEBUG_TEXT_LOG_ENABLED must be 0 or 1"
#endif

#if (APP_DRIVE_ENCODER_DEBUG_ENABLED > 1U)
#error "APP_DRIVE_ENCODER_DEBUG_ENABLED must be 0 or 1"
#endif

#if (APP_DRIVE_ENCODER_DEBUG_PERIOD_MS == 0U)
#error "APP_DRIVE_ENCODER_DEBUG_PERIOD_MS must be greater than 0"
#endif

#if (ENCODER_SERVICE_PERIOD_MS == 0U)
#error "ENCODER_SERVICE_PERIOD_MS must be greater than 0"
#endif

#if (APP_VEHICLE_STATUS_TELEMETRY_PERIOD_MS == 0U)
#error "APP_VEHICLE_STATUS_TELEMETRY_PERIOD_MS must be greater than 0"
#endif

#if ((ATTITUDE_ACTIVE_PROFILE != ATTITUDE_PROFILE_DRIVE) \
     && (ATTITUDE_ACTIVE_PROFILE != ATTITUDE_PROFILE_DRIVE_DUAL))
#error "ATTITUDE_ACTIVE_PROFILE must be DRIVE or DRIVE_DUAL"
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

/* Four-button menu sampling and software debounce */
#define BUTTON_SERVICE_PERIOD_MS            10U
#define BUTTON_DEBOUNCE_TIME_MS             30U
#define BUTTON_DEBOUNCE_SAMPLES \
    (BUTTON_DEBOUNCE_TIME_MS / BUTTON_SERVICE_PERIOD_MS)
#define APP_MENU_REFRESH_PERIOD_MS          100U

#if ((BUTTON_SERVICE_PERIOD_MS == 0U) || \
     (BUTTON_DEBOUNCE_TIME_MS < BUTTON_SERVICE_PERIOD_MS) || \
     ((BUTTON_DEBOUNCE_TIME_MS % BUTTON_SERVICE_PERIOD_MS) != 0U) || \
     (APP_MENU_REFRESH_PERIOD_MS < BUTTON_SERVICE_PERIOD_MS) || \
     ((APP_MENU_REFRESH_PERIOD_MS % BUTTON_SERVICE_PERIOD_MS) != 0U))
#error "Button or menu timing configuration is invalid"
#endif

/* Button-triggered full-vehicle diagnostic timing and safe motor demand. */
#define APP_VEHICLE_TEST_SERVICE_PERIOD_MS  10U
#define APP_VEHICLE_TEST_MOTOR_COMMAND       250
#define APP_VEHICLE_TEST_MOTOR_RUN_MS       1000U
#define APP_VEHICLE_TEST_MOTOR_STOP_MS       300U
#define APP_VEHICLE_TEST_IMU_MS             2000U
#define APP_VEHICLE_TEST_LINE_MS            2000U
#define APP_VEHICLE_TEST_UART_MS            1000U
#define APP_VEHICLE_TEST_UART_PERIOD_MS      100U
#define APP_VEHICLE_TEST_STAGE_TIMEOUT_MS   1000U

#if ((APP_VEHICLE_TEST_SERVICE_PERIOD_MS == 0U) || \
     (APP_VEHICLE_TEST_SERVICE_PERIOD_MS >= MOTOR_SPEED_COMMAND_TIMEOUT_MS) || \
     ((MOTOR_SPEED_COMMAND_TIMEOUT_MS % \
       APP_VEHICLE_TEST_SERVICE_PERIOD_MS) != 0U) || \
     (APP_VEHICLE_TEST_MOTOR_COMMAND <= 0) || \
     (APP_VEHICLE_TEST_MOTOR_COMMAND > 1000) || \
     (APP_VEHICLE_TEST_MOTOR_RUN_MS == 0U) || \
     (APP_VEHICLE_TEST_MOTOR_STOP_MS == 0U) || \
     (APP_VEHICLE_TEST_IMU_MS == 0U) || \
     (APP_VEHICLE_TEST_LINE_MS == 0U) || \
     (APP_VEHICLE_TEST_UART_MS == 0U) || \
     (APP_VEHICLE_TEST_UART_PERIOD_MS == 0U) || \
     (APP_VEHICLE_TEST_STAGE_TIMEOUT_MS == 0U))
#error "Full-vehicle diagnostic configuration is invalid"
#endif

#if ((APP_VEHICLE_TEST_MOTOR_RUN_MS % \
      APP_VEHICLE_TEST_SERVICE_PERIOD_MS) != 0U) || \
     ((APP_VEHICLE_TEST_MOTOR_STOP_MS % \
       APP_VEHICLE_TEST_SERVICE_PERIOD_MS) != 0U) || \
     ((APP_VEHICLE_TEST_UART_PERIOD_MS % \
       APP_VEHICLE_TEST_SERVICE_PERIOD_MS) != 0U)
#error "Full-vehicle diagnostic periods must align with its service period"
#endif

/* Classic CAN deferred interrupt service timing */
#define CAN_SERVICE_PERIOD_MS               1U

/* QD4310 dual-axis protocol and conservative bring-up limits */
#define QD4310_LEFT_MOTOR_ID                  0U
#define QD4310_RIGHT_MOTOR_ID                1U
#define QD4310_MOTOR_ID_MAX                  0x0FU
#define QD4310_SERVICE_PERIOD_MS             1U
#define QD4310_COMMAND_PERIOD_MS             5U
#define QD4310_FEEDBACK_STALE_MS             20U
#define QD4310_CURRENT_LIMIT_A               0.20f
#define QD4310_LOW_SPEED_LIMIT_RPM           5.0f

#if ((QD4310_LEFT_MOTOR_ID > QD4310_MOTOR_ID_MAX) || \
     (QD4310_RIGHT_MOTOR_ID > QD4310_MOTOR_ID_MAX))
#error "QD4310 motor IDs must be in range 0x00 through 0x0F"
#endif

#if (QD4310_LEFT_MOTOR_ID == QD4310_RIGHT_MOTOR_ID)
#error "QD4310 left and right motor IDs must be different"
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
#if (APP_ACTIVE_PROFILE == APP_PROFILE_DRIVE_DUAL)
#define APP_HEALTH_LEFT_MOTOR_TIMEOUT_MS     QD4310_FEEDBACK_STALE_MS
#define APP_HEALTH_RIGHT_MOTOR_TIMEOUT_MS    QD4310_FEEDBACK_STALE_MS
#else
#define APP_HEALTH_LEFT_MOTOR_TIMEOUT_MS     MOTOR_SPEED_ENCODER_TIMEOUT_MS
#define APP_HEALTH_RIGHT_MOTOR_TIMEOUT_MS    MOTOR_SPEED_ENCODER_TIMEOUT_MS
#endif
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
#define LINE_SENSOR_POSITION_LIMIT_0P1_MM        420.0f
#define LINE_SENSOR_FILTER_ALPHA                 0.35f
#define LINE_SENSOR_FILTER_MAX_STEP              0.25f
#define LINE_SENSOR_CONFIDENCE_FULL_SUM          1200U
#define LINE_SENSOR_WIDE_CONFIDENCE_SCALE        0.65f

/* 0=normal, 1=capture white background, 2=capture black line at boot. */
#define LINE_SENSOR_BOOT_CALIBRATION_TARGET     0U

/* Replace these values after on-vehicle white-background/black-line testing. */
#define LINE_SENSOR_COMPILED_CALIBRATION_VALID  0
#define LINE_SENSOR_COMPILED_BACKGROUND_VALUES \
    {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U}
#define LINE_SENSOR_COMPILED_LINE_VALUES \
    {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U}

#endif /* CONFIG_PARAMS_H */
