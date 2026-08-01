/**
 * @file    config_params.h
 * @brief   鍏ㄥ眬鍙皟绠楁硶鍙傛暟
 * @version 1.0
 * @date    2026-07-10
 *
 * @note    鍙傛暟鍗曚綅蹇呴』淇濈暀鍦ㄥ畯鍚嶆垨娉ㄩ噴涓紝閬垮厤闅愬紡閲忕翰杞崲銆? */

#ifndef CONFIG_PARAMS_H
#define CONFIG_PARAMS_H

/* App integration feature switches */
#define APP_CAN_ENABLED                     1U
#define APP_QD4310_ENABLED                  1U
#define APP_UART_TELEMETRY_ENABLED          1U
#define APP_UART_TELEMETRY_STEP_PERIOD_MS   200U

/* BMI088 accelerometer-only feed-forward pipeline */
#define ACCEL_SERVICE_PERIOD_MS             1U
#define ACCEL_SAMPLE_RATE_HZ                400.0f
#define ACCEL_SETTLING_TIME_MS              200U
#define ACCEL_CALIBRATION_SAMPLE_COUNT      1000U
#define ACCEL_FILTER_CUTOFF_HZ              5.0f
#define ACCEL_GRAVITY_MPS2                  9.80665f
#define ACCEL_CALIBRATION_XY_LIMIT_MG       300.0f
#define ACCEL_CALIBRATION_Z_TOLERANCE_MG    300.0f
#define ACCEL_CALIBRATION_DELTA_LIMIT_MG    100.0f
#define ACCEL_COMM_FAILURE_LIMIT            5U
#define ACCEL_CONTROL_MAX_AGE_MS            20U

/* Ball compensation and rocker inverse-kinematics control.
 * The BMI088 forward-axis signal is calibrated and low-pass filtered before
 * use. AXIS selects the installed sensor axis (0=X, 1=Y); SIGN maps that axis
 * to positive vehicle-forward acceleration. The physical equilibrium command
 * is phi_ff = -atan2(gain * a_forward, g).
 */
#define ROCKER_FORWARD_ACCEL_AXIS           1U
#define ROCKER_FORWARD_ACCEL_SIGN          (-1)
#define ROCKER_ACCEL_FEEDFORWARD_GAIN        1.18f
/* Continuous deadband: values outside it retain value-deadband continuity. */
#define ROCKER_ACCEL_DEADBAND_MIN_MPS2       0.03f
#define ROCKER_ACCEL_DEADBAND_MPS2           0.03f
#define ROCKER_ACCEL_DEADBAND_MAX_MPS2       0.10f
#define ROCKER_PIPE_ANGLE_SP_RAD             0.0f
#define ROCKER_PIPE_ANGLE_TRIM_RAD           0.0f
#define ROCKER_ROCKER_LENGTH                 148.0f
#define ROCKER_CRANK_LENGTH                  78.0f
#define ROCKER_COUPLER_LENGTH                35.0f
#define ROCKER_FRAME_X                       226.0f
#define ROCKER_FRAME_Y                       35.0f
/* QD4310 absolute angle when the motor arm is mechanically horizontal. */
#define ROCKER_MOTOR_ZERO_DEG              0.0f
#define ROCKER_MOTOR_DIRECTION           (+1.0f)
/* Motor command range is centered on ROCKER_MOTOR_ZERO_DEG. */
#define ROCKER_MOTOR_SOFT_LIMIT_DEG       15.0f
#define ROCKER_MOTOR_COMMAND_RATE_LIMIT_DEG_S 180.0f
#define ROCKER_PIPE_ANGLE_LIMIT_RAD               (7.5f * 0.017453292519943295f)
/* QD4310 power-on safe homing. Positive direction must increase feedback angle.
 * Startup capture is independent of the +/-15 deg post-homing run limit. */
#define ROCKER_STARTUP_USER_DELAY_MS          1500U
#define ROCKER_STARTUP_ENABLE_TIMEOUT_MS       1000U
#define ROCKER_STARTUP_ZERO_CURRENT_HOLD_MS     100U
#define ROCKER_STARTUP_LOW_SPEED_RPM             15
#define ROCKER_STARTUP_HOMING_DIRECTION        (+1)
#define ROCKER_STARTUP_ZERO_TOLERANCE_MRAD       40U
#define ROCKER_STARTUP_MAX_ERROR_MRAD           1570U
#define ROCKER_STARTUP_WRONG_DIRECTION_MRAD       50U
#define ROCKER_STARTUP_MIN_PROGRESS_MRAD          10U
#define ROCKER_STARTUP_PROGRESS_TIMEOUT_MS      1000U
#define ROCKER_STARTUP_HOMING_TIMEOUT_MS        5000U
#define ROCKER_STARTUP_SETTLE_SPEED_RPM            3
#define ROCKER_STARTUP_SETTLE_TIME_MS            200U
#define ROCKER_STARTUP_SETTLE_TIMEOUT_MS        1000U
#define ROCKER_STARTUP_MAX_CURRENT_MA           3000L
#define ROCKER_STARTUP_OVERCURRENT_TIME_MS       100U
#define ROCKER_STARTUP_ANGLE_HOLD_MS             300U
#define ROCKER_STARTUP_ANGLE_RAMP_MS            1000U


#if ((ACCEL_SERVICE_PERIOD_MS == 0U) || \
     (ACCEL_SETTLING_TIME_MS == 0U) || \
     (ACCEL_CALIBRATION_SAMPLE_COUNT == 0U) || \
     (ACCEL_COMM_FAILURE_LIMIT == 0U) || \
     (ACCEL_CONTROL_MAX_AGE_MS == 0U))
#error "Accelerometer service and calibration parameters must be greater than zero"
#endif

#if (ACCEL_CALIBRATION_SAMPLE_COUNT > 65535U)
#error "ACCEL_CALIBRATION_SAMPLE_COUNT must fit uint16_t"
#endif

#if (ROCKER_FORWARD_ACCEL_AXIS > 1U)
#error "ROCKER_FORWARD_ACCEL_AXIS must be 0 (X) or 1 (Y)"
#endif

#if ((ROCKER_FORWARD_ACCEL_SIGN != 1) && \
     (ROCKER_FORWARD_ACCEL_SIGN != -1))
#error "ROCKER_FORWARD_ACCEL_SIGN must be +1 or -1"
#endif

#if ((ROCKER_STARTUP_LOW_SPEED_RPM <= 0) || \
     (ROCKER_STARTUP_LOW_SPEED_RPM > 1000))
#error "ROCKER_STARTUP_LOW_SPEED_RPM must be in the range 1..1000"
#endif

#if ((ROCKER_STARTUP_HOMING_DIRECTION != 1) && \
     (ROCKER_STARTUP_HOMING_DIRECTION != -1))
#error "ROCKER_STARTUP_HOMING_DIRECTION must be +1 or -1"
#endif

#if ((ROCKER_STARTUP_ZERO_TOLERANCE_MRAD == 0U) || \
     (ROCKER_STARTUP_ZERO_TOLERANCE_MRAD >= ROCKER_STARTUP_MAX_ERROR_MRAD) || \
     (ROCKER_STARTUP_MAX_ERROR_MRAD >= 3141U))
#error "QD4310 startup angle limits are invalid"
#endif

#if ((ROCKER_STARTUP_WRONG_DIRECTION_MRAD == 0U) || \
     (ROCKER_STARTUP_MIN_PROGRESS_MRAD == 0U) || \
     (ROCKER_STARTUP_USER_DELAY_MS == 0U) || \
     (ROCKER_STARTUP_ENABLE_TIMEOUT_MS == 0U) || \
     (ROCKER_STARTUP_ZERO_CURRENT_HOLD_MS == 0U) || \
     (ROCKER_STARTUP_PROGRESS_TIMEOUT_MS == 0U) || \
     (ROCKER_STARTUP_HOMING_TIMEOUT_MS == 0U) || \
     (ROCKER_STARTUP_SETTLE_TIME_MS == 0U) || \
     (ROCKER_STARTUP_SETTLE_TIMEOUT_MS == 0U) || \
     (ROCKER_STARTUP_OVERCURRENT_TIME_MS == 0U) || \
     (ROCKER_STARTUP_ANGLE_RAMP_MS == 0U))
#error "QD4310 startup timing and progress parameters must be greater than zero"
#endif

#if ((ROCKER_STARTUP_SETTLE_SPEED_RPM < 0) || \
     (ROCKER_STARTUP_SETTLE_SPEED_RPM >= ROCKER_STARTUP_LOW_SPEED_RPM))
#error "ROCKER_STARTUP_SETTLE_SPEED_RPM must be below the homing speed"
#endif

#if ((ROCKER_STARTUP_MAX_CURRENT_MA <= 0L) || \
     (ROCKER_STARTUP_MAX_CURRENT_MA > 10000L))
#error "ROCKER_STARTUP_MAX_CURRENT_MA must be in the range 1..10000"
#endif

#if (APP_CAN_ENABLED > 1U)
#error "APP_CAN_ENABLED must be 0 or 1"
#endif

#if (APP_QD4310_ENABLED > 1U)
#error "APP_QD4310_ENABLED must be 0 or 1"
#endif

#if APP_QD4310_ENABLED && !APP_CAN_ENABLED
#error "APP_QD4310_ENABLED requires APP_CAN_ENABLED"
#endif

#if (APP_UART_TELEMETRY_ENABLED > 1U)
#error "APP_UART_TELEMETRY_ENABLED must be 0 or 1"
#endif

#if (APP_UART_TELEMETRY_STEP_PERIOD_MS == 0U)
#error "APP_UART_TELEMETRY_STEP_PERIOD_MS must be greater than 0"
#endif

/* 濮挎€佽В绠楄緭鍏ヤ笌鏍″噯 */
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

/* 濮挎€佽瀺鍚堜笌闈欐 bias 璺熻釜 */
#define ATTITUDE_MOTION_TIME_CONSTANT_S     0.05f
#define ATTITUDE_STATIONARY_GYRO_DPS        1.2f
#define ATTITUDE_STATIONARY_ENTER_S         0.5f
#define ATTITUDE_STATIONARY_EXIT_S          0.5f
#define ATTITUDE_STATIONARY_EXIT_LEVEL      0.2f
#define ATTITUDE_BIAS_TIME_CONSTANT_S       20.0f
#define ATTITUDE_GRAVITY_GAIN               2.5f

/* 闄€铻烘俯婕傚湪绾垮洖褰?*/
#define ATTITUDE_TEMP_WINDOW_TIME_S         0.5f
#define ATTITUDE_TEMP_MIN_SPAN_C            5.0f
#define ATTITUDE_TEMP_MIN_M2_C2             20.0f
#define ATTITUDE_TEMP_MIN_OBSERVATIONS      20U
#define ATTITUDE_TEMP_SLOPE_MAX_DPS_PER_C   0.5f
#define ATTITUDE_TEMP_EXTRAPOLATION_MAX_C   2.0f

/* SSD1315 OLED blocking init timing */
#define OLED_SERVICE_PERIOD_MS              1U
#define OLED_REFRESH_PERIOD_MS              100U
#define OLED_POWERUP_DELAY_MS               100U
#define OLED_TRANSFER_TIMEOUT_MS            50U
#define OLED_INIT_BLOCKING_TIMEOUT_MS       500U
#define OLED_POWERUP_DELAY_TICKS \
    (OLED_POWERUP_DELAY_MS / OLED_SERVICE_PERIOD_MS)
#define OLED_TRANSFER_TIMEOUT_TICKS \
    (OLED_TRANSFER_TIMEOUT_MS / OLED_SERVICE_PERIOD_MS)
#define OLED_INIT_BLOCKING_CYCLES \
    (OLED_INIT_BLOCKING_TIMEOUT_MS / OLED_SERVICE_PERIOD_MS)

/* Per-module cold-start delays (blocking during init, ms) */
#define COLDSTART_SPI_MS                    10U
#define COLDSTART_I2C_MS                    10U
#define COLDSTART_IMU_ACCEL_MS              20U
#define COLDSTART_IMU_GYRO_MS               30U
#define COLDSTART_OLED_VDD_MS               100U
#define COLDSTART_MOTOR_MS                  10U
#define COLDSTART_LINE_SENSOR_MS            20U

/* Classic CAN deferred interrupt service timing */
#define CAN_SERVICE_PERIOD_MS               1U

/* QD4310 balance actuator (independent from the TB6612 traction motors).
 * QDrive's reference examples use node ID 0. Because this product has only
 * one QD4310 on CAN, the driver probes 0x00..0x0F at startup and locks onto
 * the first valid feedback frame. QD4310_NODE_ID is the preferred first ID. */
#define QD4310_NODE_ID                       1U
#define QD4310_AUTO_DISCOVERY_ENABLED        1U
#define QD4310_DISCOVERY_POLL_PERIOD_MS     20U
#define QD4310_DISCOVERY_PREFERRED_PROBES      4U
#define QD4310_SERVICE_PERIOD_MS             1U
#define QD4310_ACTIVE_COMMAND_PERIOD_MS      5U
#define QD4310_IDLE_POLL_PERIOD_MS          20U
#define QD4310_OFFLINE_POLL_PERIOD_MS       500U
#define QD4310_CONTROL_WATCHDOG_MS          20U
#define QD4310_FEEDBACK_TIMEOUT_MS         100U
#define QD4310_STARTUP_GRACE_MS            500U
#define QD4310_RX_SERVICE_LIMIT              8U

#if (QD4310_NODE_ID > 0x0FU)
#error "QD4310_NODE_ID must be in the range 0x00..0x0F"
#endif

#if ((QD4310_AUTO_DISCOVERY_ENABLED != 0U) && \
     (QD4310_AUTO_DISCOVERY_ENABLED != 1U))
#error "QD4310_AUTO_DISCOVERY_ENABLED must be 0 or 1"
#endif

#if ((QD4310_DISCOVERY_PREFERRED_PROBES == 0U) || \
     (QD4310_DISCOVERY_PREFERRED_PROBES > 255U))
#error "QD4310_DISCOVERY_PREFERRED_PROBES must be in the range 1..255"
#endif

#if ((QD4310_DISCOVERY_POLL_PERIOD_MS == 0U) || \
     (QD4310_DISCOVERY_PREFERRED_PROBES == 0U) || \
     (QD4310_SERVICE_PERIOD_MS == 0U) || \
     (QD4310_ACTIVE_COMMAND_PERIOD_MS == 0U) || \
     (QD4310_IDLE_POLL_PERIOD_MS == 0U) || \
     (QD4310_OFFLINE_POLL_PERIOD_MS == 0U) || \
     (QD4310_CONTROL_WATCHDOG_MS == 0U) || \
     (QD4310_FEEDBACK_TIMEOUT_MS == 0U) || \
     (QD4310_RX_SERVICE_LIMIT == 0U))
#error "QD4310 service and timeout parameters must be greater than zero"
#endif

#if (QD4310_ACTIVE_COMMAND_PERIOD_MS > QD4310_CONTROL_WATCHDOG_MS)
#error "QD4310 command period must not exceed the control watchdog"
#endif

#if (QD4310_CONTROL_WATCHDOG_MS >= QD4310_FEEDBACK_TIMEOUT_MS)
#error "QD4310 control watchdog must be shorter than feedback timeout"
#endif

/* Ganwei 8-channel line sensor processing */
#define LINE_SENSOR_SERVICE_PERIOD_MS           1U
#define LINE_SENSOR_ADC_MAX_VALUE               4095U
#define LINE_SENSOR_NORMALIZED_MAX              255U
#define LINE_SENSOR_LINE_ON_THRESHOLD           170U
#define LINE_SENSOR_LINE_OFF_THRESHOLD          85U
#define LINE_SENSOR_MIN_TOTAL_NORMALIZED        100U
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

/* Line-follower cascaded control (compile-time defaults; runtime tuned via menu) */
#define LINE_FOLLOWER_SERVICE_PERIOD_MS      5U
/* 发车后终点检测的武装延迟 */
#define LINE_FOLLOWER_FINISH_ARM_MS         500U
#define LINE_FOLLOWER_INTEGRAL_MAX           2000

#if (LINE_FOLLOWER_FINISH_ARM_MS < LINE_FOLLOWER_SERVICE_PERIOD_MS)
#error "LINE_FOLLOWER_FINISH_ARM_MS must cover at least one service period"
#endif

/* Menu & button service timing */
#define MENU_SERVICE_PERIOD_MS               50U
#define BUTTON_SERVICE_PERIOD_MS             5U

#endif /* CONFIG_PARAMS_H */
