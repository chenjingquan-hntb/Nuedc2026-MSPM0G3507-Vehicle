/**
 * @file    app_motor_adapter.h
 * @brief   App-command to wheel-speed execution adapter
 * @version 1.0
 * @date    2026-07-24
 */

#ifndef APP_MOTOR_ADAPTER_H
#define APP_MOTOR_ADAPTER_H

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Initialize the wheel-speed execution module. */
int AppMotorAdapter_Init(void);

/** @brief Force safe motor state and deinitialize the execution module. */
int AppMotorAdapter_DeInit(void);

/** @brief Verify the motor execution chain without enabling output. */
int AppMotorAdapter_SelfTest(void);

/** @brief Immediately coast both motors and disable the bridge. */
int AppMotorAdapter_ForceSafe(void);

/** @brief Consume the latest App command and execute one speed update. */
int AppMotorAdapter_Service(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_MOTOR_ADAPTER_H */
