/**
 * @file    config_gimbal.h
 * @brief   Two-axis gimbal camera and installation calibration
 * @version 1.0
 * @date    2026-07-18
 *
 * @note    Placeholder values keep the firmware buildable before bench calibration.
 * @warning MOTOR_ARMED must remain forbidden while GIMBAL_CALIBRATION_VALID is zero.
 */

#ifndef CONFIG_GIMBAL_H
#define CONFIG_GIMBAL_H

#define GIMBAL_CALIBRATION_VALID          0U

#define GIMBAL_CAMERA_FOCAL_LENGTH_X_PX  1.0f
#define GIMBAL_CAMERA_FOCAL_LENGTH_Y_PX  1.0f
#define GIMBAL_CAMERA_IMAGE_Y_SIGN        1

/* BMI088 body to camera active rotation; identity is an uncalibrated placeholder. */
#define GIMBAL_BODY_TO_CAMERA_Q_W         1.0f
#define GIMBAL_BODY_TO_CAMERA_Q_X         0.0f
#define GIMBAL_BODY_TO_CAMERA_Q_Y         0.0f
#define GIMBAL_BODY_TO_CAMERA_Q_Z         0.0f

#define GIMBAL_YAW_MOTOR_SIGN             1
#define GIMBAL_PITCH_MOTOR_SIGN           1

#define GIMBAL_TARGET_RAY_Z_MIN           0.05f
#define GIMBAL_VISION_IMU_SKEW_MAX_MS     5U

#if (GIMBAL_CALIBRATION_VALID > 1U)
#error "GIMBAL_CALIBRATION_VALID must be 0 or 1"
#endif

#if ((GIMBAL_CAMERA_IMAGE_Y_SIGN != 1) && \
     (GIMBAL_CAMERA_IMAGE_Y_SIGN != -1))
#error "GIMBAL_CAMERA_IMAGE_Y_SIGN must be +1 or -1"
#endif

#if ((GIMBAL_YAW_MOTOR_SIGN != 1) && (GIMBAL_YAW_MOTOR_SIGN != -1))
#error "GIMBAL_YAW_MOTOR_SIGN must be +1 or -1"
#endif

#if ((GIMBAL_PITCH_MOTOR_SIGN != 1) && (GIMBAL_PITCH_MOTOR_SIGN != -1))
#error "GIMBAL_PITCH_MOTOR_SIGN must be +1 or -1"
#endif

#endif /* CONFIG_GIMBAL_H */
