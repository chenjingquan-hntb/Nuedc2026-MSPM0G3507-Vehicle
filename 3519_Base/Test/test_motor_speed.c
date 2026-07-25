/**
 * @file    test_motor_speed.c
 * @brief   TB6612 BSP and dual speed-loop deterministic tests
 * @version 1.0
 * @date    2026-07-24
 */

#ifdef INCLUDE_TESTS

#include "test_motor_speed.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "BSP/bsp_tb6612.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "Module/motor_speed.h"
#include "System/sys_event.h"
#include "System/sys_tick.h"

/** @brief Advance the deterministic 1 ms test clock. */
static int advance_time(uint32_t duration_ms)
{
    uint32_t elapsed_ms;

    if (duration_ms == 0U) return ERR_RANGE;
    for (elapsed_ms = 0U; elapsed_ms < duration_ms; elapsed_ms++) {
        AppTick_IRQHandler();
    }
    return ERR_OK;
}

/** @brief Publish one signed sample for each encoder and dispatch it. */
static int publish_encoder_pair(int32_t left_delta, int32_t right_delta)
{
    int ret = Event_PublishValue(EVENT_ENCODER_LEFT_UPDATE,
                                 (uint32_t)left_delta);

    if (ret != ERR_OK) return ret;
    ret = Event_PublishValue(EVENT_ENCODER_RIGHT_UPDATE,
                             (uint32_t)right_delta);
    if (ret != ERR_OK) return ret;
    return Event_Dispatch(EVENT_DISPATCH_LIMIT);
}

/** @brief Reset event subscriptions and initialize a safe controller. */
static int reset_controller(void)
{
    int ret = MotorSpeed_DeInit();

    if ((ret != ERR_OK) && (ret != ERR_NOT_INIT)) return ret;
    ret = Event_Init();
    if (ret != ERR_OK) return ret;
    return MotorSpeed_Init();
}

/** @brief Preserve a test failure while still returning hardware to safe state. */
static int finish_controller(int result)
{
    int ret = MotorSpeed_DeInit();

    if ((result == ERR_OK) && (ret != ERR_OK)) return ret;
    return result;
}

/**
 * @brief Verify BSP direction, stop modes, standby, and lifecycle state.
 * @note The BSP keeps physical STBY low for every INCLUDE_TESTS build.
 */
static int test_bsp_output_modes(void)
{
    BSP_Tb6612_Status_t status;
    int ret;

    if (BSP_Tb6612_SetStandby(true) != ERR_NOT_INIT) return ERR_FAULT;
    ret = BSP_Tb6612_Init();
    if (ret != ERR_OK) return ret;
    ret = BSP_Tb6612_SetStandby(true);
    if (ret == ERR_OK) {
        ret = BSP_Tb6612_SetOutput(BSP_TB6612_CHANNEL_LEFT, 2500);
    }
    if (ret == ERR_OK) {
        ret = BSP_Tb6612_SetOutput(BSP_TB6612_CHANNEL_RIGHT, -3000);
    }
    if (ret == ERR_OK) ret = BSP_Tb6612_GetStatus(&status);
    if ((ret == ERR_OK) && ((!status.standby_enabled) ||
        (status.duty_permyriad[BSP_TB6612_CHANNEL_LEFT] != 2500) ||
        (status.duty_permyriad[BSP_TB6612_CHANNEL_RIGHT] != -3000))) {
        ret = ERR_FAULT;
    }
    if (ret == ERR_OK) ret = BSP_Tb6612_Stop(BSP_TB6612_STOP_BRAKE);
    if (ret == ERR_OK) ret = BSP_Tb6612_GetStatus(&status);
    if ((ret == ERR_OK) && ((status.stop_mode != BSP_TB6612_STOP_BRAKE) ||
        (status.duty_permyriad[BSP_TB6612_CHANNEL_LEFT] != 0) ||
        (status.duty_permyriad[BSP_TB6612_CHANNEL_RIGHT] != 0))) {
        ret = ERR_FAULT;
    }
    if (ret == ERR_OK) ret = BSP_Tb6612_SetStandby(false);
    if (ret == ERR_OK) ret = BSP_Tb6612_GetStatus(&status);
    if ((ret == ERR_OK) && status.standby_enabled) ret = ERR_FAULT;
    {
        int deinit_ret = BSP_Tb6612_DeInit();
        return ((ret == ERR_OK) && (deinit_ret != ERR_OK)) ? deinit_ret : ret;
    }
}

/** @brief Verify public entry checks and target bounds. */
static int test_entry_checks(void)
{
    MotorSpeed_Status_t status;
    int ret = MotorSpeed_DeInit();

    if ((ret != ERR_OK) && (ret != ERR_NOT_INIT)) return ret;
    if (MotorSpeed_SetTargets(0, 0) != ERR_NOT_INIT) return ERR_FAULT;
    if (MotorSpeed_GetStatus(NULL) != ERR_PARAM) return ERR_FAULT;
    ret = reset_controller();
    if (ret != ERR_OK) return ret;
    if (MotorSpeed_SetTargets(MOTOR_SPEED_TARGET_MAX_COUNTS_PER_S + 1,
                              0) != ERR_RANGE) ret = ERR_FAULT;
    if (ret == ERR_OK) ret = MotorSpeed_GetStatus(&status);
    if ((ret == ERR_OK) && (!status.initialized)) ret = ERR_FAULT;
    return finish_controller(ret);
}

/** @brief Verify negative event payloads retain their signed count value. */
static int test_signed_encoder_measurement(void)
{
    MotorSpeed_Status_t status;
    int ret = reset_controller();

    if (ret != ERR_OK) return ret;
    ret = publish_encoder_pair(-5, 7);
    if (ret == ERR_OK) ret = advance_time(MOTOR_SPEED_CONTROL_PERIOD_MS);
    if (ret == ERR_OK) ret = MotorSpeed_Service();
    if (ret == ERR_OK) ret = MotorSpeed_GetStatus(&status);
    if ((ret == ERR_OK) &&
        ((status.axis[MOTOR_SPEED_AXIS_LEFT].raw_speed_cps != -500) ||
         (status.axis[MOTOR_SPEED_AXIS_RIGHT].raw_speed_cps != 700) ||
         (!status.axis[MOTOR_SPEED_AXIS_LEFT].encoder_seen) ||
         (!status.axis[MOTOR_SPEED_AXIS_RIGHT].encoder_seen))) {
        ret = ERR_FAULT;
    }
    return finish_controller(ret);
}

/** @brief Verify PI outputs follow the sign of independent wheel targets. */
static int test_pi_output_sign(void)
{
    MotorSpeed_Status_t status;
    BSP_Tb6612_Status_t bsp_status;
    int ret = reset_controller();

    if (ret != ERR_OK) return ret;
    ret = MotorSpeed_SetTargets(5000, -5000);
    if (ret == ERR_OK) ret = publish_encoder_pair(0, 0);
    if (ret == ERR_OK) ret = advance_time(MOTOR_SPEED_CONTROL_PERIOD_MS);
    if (ret == ERR_OK) ret = MotorSpeed_Service();
    if (ret == ERR_OK) ret = MotorSpeed_GetStatus(&status);
    if (ret == ERR_OK) ret = BSP_Tb6612_GetStatus(&bsp_status);
    if ((ret == ERR_OK) &&
        ((status.axis[MOTOR_SPEED_AXIS_LEFT].output_permyriad <= 0) ||
         (status.axis[MOTOR_SPEED_AXIS_RIGHT].output_permyriad >= 0) ||
         (!bsp_status.standby_enabled))) {
        ret = ERR_FAULT;
    }
    return finish_controller(ret);
}

/** @brief Drive sustained error and verify controller saturation bounds. */
static int test_output_limits(void)
{
    MotorSpeed_Status_t status;
    uint8_t iteration;
    int ret = reset_controller();

    if (ret != ERR_OK) return ret;
    for (iteration = 0U; iteration < 25U; iteration++) {
        ret = MotorSpeed_SetTargets(MOTOR_SPEED_TARGET_MAX_COUNTS_PER_S,
                                    MOTOR_SPEED_TARGET_MAX_COUNTS_PER_S);
        if (ret == ERR_OK) ret = publish_encoder_pair(0, 0);
        if (ret == ERR_OK) ret = advance_time(MOTOR_SPEED_CONTROL_PERIOD_MS);
        if (ret == ERR_OK) ret = MotorSpeed_Service();
        if (ret != ERR_OK) break;
    }
    if (ret == ERR_OK) ret = MotorSpeed_GetStatus(&status);
    if ((ret == ERR_OK) &&
        ((status.axis[MOTOR_SPEED_AXIS_LEFT].output_permyriad !=
          MOTOR_SPEED_OUTPUT_MAX_PERMYRIAD) ||
         (status.axis[MOTOR_SPEED_AXIS_LEFT].integral_permyriad >
          MOTOR_SPEED_INTEGRAL_LIMIT_PERMYRIAD) ||
         (status.axis[MOTOR_SPEED_AXIS_RIGHT].output_permyriad !=
          MOTOR_SPEED_OUTPUT_MAX_PERMYRIAD) ||
         (status.axis[MOTOR_SPEED_AXIS_RIGHT].integral_permyriad >
          MOTOR_SPEED_INTEGRAL_LIMIT_PERMYRIAD))) {
        ret = ERR_FAULT;
    }
    return finish_controller(ret);
}

/** @brief Verify opposite measured motion blocks immediate reverse torque. */
static int test_reversal_guard(void)
{
    MotorSpeed_Status_t status;
    int ret = reset_controller();

    if (ret != ERR_OK) return ret;
    ret = MotorSpeed_SetTargets(5000, 0);
    if (ret == ERR_OK) ret = publish_encoder_pair(-2, 0);
    if (ret == ERR_OK) ret = advance_time(MOTOR_SPEED_CONTROL_PERIOD_MS);
    if (ret == ERR_OK) ret = MotorSpeed_Service();
    if (ret == ERR_OK) ret = MotorSpeed_GetStatus(&status);
    if ((ret == ERR_OK) &&
        ((!status.axis[MOTOR_SPEED_AXIS_LEFT].reversal_blocked) ||
         (status.axis[MOTOR_SPEED_AXIS_LEFT].output_permyriad != 0) ||
         (status.axis[MOTOR_SPEED_AXIS_LEFT].integral_permyriad != 0))) {
        ret = ERR_FAULT;
    }
    return finish_controller(ret);
}

/** @brief Verify missing commands coast both bridges after the timeout. */
static int test_command_timeout(void)
{
    MotorSpeed_Status_t status;
    BSP_Tb6612_Status_t bsp_status;
    uint8_t iteration;
    int ret = reset_controller();

    if (ret != ERR_OK) return ret;
    ret = MotorSpeed_SetTargets(5000, 5000);
    for (iteration = 0U; (iteration < 11U) && (ret == ERR_OK); iteration++) {
        ret = publish_encoder_pair(0, 0);
        if (ret == ERR_OK) ret = advance_time(MOTOR_SPEED_CONTROL_PERIOD_MS);
        if (ret == ERR_OK) ret = MotorSpeed_Service();
    }
    if (ret != ERR_COMM_LOST) return finish_controller(ERR_FAULT);
    ret = MotorSpeed_GetStatus(&status);
    if (ret == ERR_OK) ret = BSP_Tb6612_GetStatus(&bsp_status);
    if ((ret == ERR_OK) && ((!status.command_stale) ||
        status.outputs_enabled || bsp_status.standby_enabled)) ret = ERR_FAULT;
    return finish_controller(ret);
}

/** @brief Verify stale encoder events shut down outputs before command expiry. */
static int test_encoder_timeout(void)
{
    MotorSpeed_Status_t status;
    BSP_Tb6612_Status_t bsp_status;
    int ret = reset_controller();

    if (ret != ERR_OK) return ret;
    ret = MotorSpeed_SetTargets(5000, 5000);
    if (ret == ERR_OK) ret = publish_encoder_pair(0, 0);
    if (ret == ERR_OK) ret = advance_time(MOTOR_SPEED_CONTROL_PERIOD_MS);
    if (ret == ERR_OK) ret = MotorSpeed_Service();
    if (ret == ERR_OK) {
        ret = advance_time(MOTOR_SPEED_ENCODER_TIMEOUT_MS +
                           MOTOR_SPEED_CONTROL_PERIOD_MS);
    }
    if (ret == ERR_OK) ret = MotorSpeed_Service();
    if (ret != ERR_COMM_LOST) return finish_controller(ERR_FAULT);
    ret = MotorSpeed_GetStatus(&status);
    if (ret == ERR_OK) ret = BSP_Tb6612_GetStatus(&bsp_status);
    if ((ret == ERR_OK) &&
        ((!status.axis[MOTOR_SPEED_AXIS_LEFT].encoder_stale) ||
         (!status.axis[MOTOR_SPEED_AXIS_RIGHT].encoder_stale) ||
         status.outputs_enabled || bsp_status.standby_enabled)) {
        ret = ERR_FAULT;
    }
    return finish_controller(ret);
}

/** @brief Run all deterministic motor execution tests in safe order. */
int Test_MotorSpeed_RunAll(void)
{
    int ret = test_bsp_output_modes();

    if (ret == ERR_OK) ret = test_entry_checks();
    if (ret == ERR_OK) ret = test_signed_encoder_measurement();
    if (ret == ERR_OK) ret = test_pi_output_sign();
    if (ret == ERR_OK) ret = test_output_limits();
    if (ret == ERR_OK) ret = test_reversal_guard();
    if (ret == ERR_OK) ret = test_command_timeout();
    if (ret == ERR_OK) ret = test_encoder_timeout();
    return ret;
}

#endif /* INCLUDE_TESTS */