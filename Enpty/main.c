/*
 * Copyright (c) 2021, Texas Instruments Incorporated
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "ti_msp_dl_config.h"
#include <stdbool.h>
#include "System/sys_tick.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "App/app_scheduler.h"
#include "App/app_qd_control.h"
#if APP_CAN_ENABLED
#include "BSP/bsp_can.h"
#if APP_QD4310_ENABLED
#include "BSP/bsp_qd4310.h"
#endif
#endif
#include "BSP/bsp_button.h"
#include "BSP/bsp_i2c.h"
#include "BSP/bsp_line_sensor.h"
#include "BSP/bsp_motor.h"
#include "BSP/bsp_spi.h"
#include "BSP/bsp_uart.h"
#include "Module/accel_processor.h"
#include "Module/imu.h"
#include "Module/rocker_kinematics.h"
#include "Module/line_follower.h"
#include "Module/line_sensor.h"
#include "Module/menu.h"
#include "Module/nv_storage.h"
#include "Module/oled.h"
#include "System/sys_debug.h"
#ifdef INCLUDE_TESTS
#include "Test/test_line_sensor.h"
#include "Test/test_oled.h"
#endif

/* ---- BMI088 acceleration snapshots for OLED, telemetry and feed-forward ---- */
static AccelProcessor_Output_t G_accel_output;
static AccelProcessor_Status_t G_accel_status;
static AccelProcessor_State_t G_accel_reported_state = ACCEL_PROCESSOR_OFF;
static bool G_imu_ready;
static bool G_line_sensor_self_test_reported;
static bool G_oled_degraded;
#if APP_CAN_ENABLED && APP_QD4310_ENABLED
static float G_rocker_forward_accel_mps2;
static float G_rocker_feedforward_rad;
static float G_rocker_pipe_request_rad;
static float G_rocker_pipe_command_rad;
static bool G_rocker_pipe_saturated;
#define ROCKER_TWO_PI_MRAD         6283U
#define ROCKER_HALF_TURN_MRAD      (ROCKER_TWO_PI_MRAD / 2U)

typedef struct {
    AppQdControl_State_t state;
    AppQdControl_Fault_t fault;
    uint32_t state_enter_tick;
    uint32_t homing_start_tick;
    uint32_t last_progress_tick;
    uint32_t settle_stable_tick;
    uint32_t overcurrent_start_tick;
    uint32_t best_error_mrad;
    uint32_t motor_smoothing_tick;
    float motor_smoothed_unwrapped_mrad;
    bool settle_stable;
    bool overcurrent_active;
    bool motor_smoothing_valid;
} RockerStartupContext_t;

static RockerStartupContext_t G_rocker_startup;
static bool G_qd_restart_requested;
static uint32_t G_qd_last_clear_error_tick;

static int32_t rocker_shortest_delta_mrad(uint16_t current_mrad,
                                          uint16_t target_mrad)
{
    int32_t delta = (int32_t)target_mrad - (int32_t)current_mrad;

    if (delta > (int32_t)ROCKER_HALF_TURN_MRAD) {
        delta -= (int32_t)ROCKER_TWO_PI_MRAD;
    } else if (delta < -(int32_t)ROCKER_HALF_TURN_MRAD) {
        delta += (int32_t)ROCKER_TWO_PI_MRAD;
    }
    return delta;
}

static uint32_t rocker_abs_mrad(int32_t value)
{
    return (value < 0) ? (uint32_t)(-value) : (uint32_t)value;
}

static uint16_t rocker_wrap_mrad(int32_t angle_mrad)
{
    while (angle_mrad < 0) angle_mrad += (int32_t)ROCKER_TWO_PI_MRAD;
    while (angle_mrad >= (int32_t)ROCKER_TWO_PI_MRAD) {
        angle_mrad -= (int32_t)ROCKER_TWO_PI_MRAD;
    }
    return (uint16_t)angle_mrad;
}

static float rocker_wrap_mrad_float(float angle_mrad)
{
    while (angle_mrad < 0.0f) angle_mrad += (float)ROCKER_TWO_PI_MRAD;
    while (angle_mrad >= (float)ROCKER_TWO_PI_MRAD) {
        angle_mrad -= (float)ROCKER_TWO_PI_MRAD;
    }
    return angle_mrad;
}

static uint16_t rocker_motor_zero_mrad(void)
{
    float zero_mrad = ROCKER_MOTOR_ZERO_DEG *
                      0.017453292519943295f * 1000.0f;

    zero_mrad = rocker_wrap_mrad_float(zero_mrad);
    return (uint16_t)(zero_mrad + 0.5f);
}

static float rocker_apply_continuous_accel_deadband(float value)
{
    float deadband = ROCKER_ACCEL_DEADBAND_MPS2;

    if (deadband < ROCKER_ACCEL_DEADBAND_MIN_MPS2) {
        deadband = ROCKER_ACCEL_DEADBAND_MIN_MPS2;
    } else if (deadband > ROCKER_ACCEL_DEADBAND_MAX_MPS2) {
        deadband = ROCKER_ACCEL_DEADBAND_MAX_MPS2;
    }

    if (value > deadband) return value - deadband;
    if (value < -deadband) return value + deadband;
    return 0.0f;
}

static void rocker_motor_smoother_seed(uint16_t target_mrad, uint32_t now)
{
    G_rocker_startup.motor_smoothed_unwrapped_mrad = (float)target_mrad;
    G_rocker_startup.motor_smoothing_tick = now;
    G_rocker_startup.motor_smoothing_valid = true;
}

static uint16_t rocker_smooth_motor_target(uint16_t target_mrad, uint32_t now)
{
    float current_wrapped_mrad;
    float delta_mrad;
    float max_step_mrad;
    float output_mrad;
    uint32_t elapsed_ms;

    if (!G_rocker_startup.motor_smoothing_valid) {
        rocker_motor_smoother_seed(target_mrad, now);
        return target_mrad;
    }

    elapsed_ms = now - G_rocker_startup.motor_smoothing_tick;
    if (elapsed_ms == 0U) {
        output_mrad = rocker_wrap_mrad_float(
            G_rocker_startup.motor_smoothed_unwrapped_mrad);
        return (uint16_t)(output_mrad + 0.5f);
    }

    current_wrapped_mrad = rocker_wrap_mrad_float(
        G_rocker_startup.motor_smoothed_unwrapped_mrad);
    delta_mrad = (float)target_mrad - current_wrapped_mrad;
    if (delta_mrad > ((float)ROCKER_TWO_PI_MRAD * 0.5f)) {
        delta_mrad -= (float)ROCKER_TWO_PI_MRAD;
    } else if (delta_mrad < -((float)ROCKER_TWO_PI_MRAD * 0.5f)) {
        delta_mrad += (float)ROCKER_TWO_PI_MRAD;
    }

    /* deg/s * rad/deg * ms gives mrad; only fast changes are limited. */
    max_step_mrad = ROCKER_MOTOR_COMMAND_RATE_LIMIT_DEG_S *
                    0.017453292519943295f * (float)elapsed_ms;
    if (delta_mrad > max_step_mrad) {
        delta_mrad = max_step_mrad;
    } else if (delta_mrad < -max_step_mrad) {
        delta_mrad = -max_step_mrad;
    }

    G_rocker_startup.motor_smoothed_unwrapped_mrad += delta_mrad;
    G_rocker_startup.motor_smoothing_tick = now;
    output_mrad = rocker_wrap_mrad_float(
        G_rocker_startup.motor_smoothed_unwrapped_mrad);
    return (uint16_t)(output_mrad + 0.5f);
}

static void rocker_startup_reset(uint32_t now)
{
    G_rocker_startup.state = APP_QD_CONTROL_STATE_WAIT_READY;
    G_rocker_startup.fault = APP_QD_CONTROL_FAULT_NONE;
    G_rocker_startup.state_enter_tick = now;
    G_rocker_startup.homing_start_tick = now;
    G_rocker_startup.last_progress_tick = now;
    G_rocker_startup.settle_stable_tick = now;
    G_rocker_startup.overcurrent_start_tick = now;
    G_rocker_startup.best_error_mrad = 0U;
    G_rocker_startup.motor_smoothing_tick = now;
    G_rocker_startup.motor_smoothed_unwrapped_mrad = 0.0f;
    G_rocker_startup.settle_stable = false;
    G_rocker_startup.overcurrent_active = false;
    G_rocker_startup.motor_smoothing_valid = false;
}

static void rocker_startup_enter(AppQdControl_State_t state, uint32_t now)
{
    G_rocker_startup.state = state;
    G_rocker_startup.state_enter_tick = now;
    G_rocker_startup.settle_stable = false;
    G_rocker_startup.overcurrent_active = false;
}
#endif
#if APP_CAN_ENABLED
static bool G_can_ready;
#if APP_QD4310_ENABLED
static bool G_qd4310_ready;
#endif
#endif
#if LINE_SENSOR_BOOT_CALIBRATION_TARGET != 0U
static uint8_t G_line_sensor_calibration_report_step;
#endif

/** Poll one fresh accelerometer sample and isolate IMU faults. */
static int accel_service_task(void)
{
    if (!G_imu_ready) return ERR_OK;
    (void)AccelProcessor_Service(AppTick_Get());
    (void)AccelProcessor_GetStatus(&G_accel_status);
    (void)AccelProcessor_GetOutput(&G_accel_output);

    if (G_accel_status.state != G_accel_reported_state) {
        Log_Level_t level = (G_accel_status.state == ACCEL_PROCESSOR_DEGRADED) ?
                            LOG_ERROR : LOG_INFO;
        (void)Debug_Log(level, "ACC", "state %s -> %s, samples=%u/%u err=%d",
                        AccelProcessor_StateName(G_accel_reported_state),
                        AccelProcessor_StateName(G_accel_status.state),
                        (unsigned int)G_accel_status.calibration_samples,
                        (unsigned int)G_accel_status.calibration_target,
                        G_accel_status.last_error);
        G_accel_reported_state = G_accel_status.state;
    }

    if (G_accel_status.state == ACCEL_PROCESSOR_DEGRADED) {
        G_accel_output.valid = false;
    }
    return ERR_OK;
}

/* UART is DMA-backed; keep overrun reports rate-limited to avoid log flooding. */
#define OVERRUN_LOG_INTERVAL  1000

#if APP_UART_TELEMETRY_ENABLED
typedef enum {
    TELEMETRY_REPORT_ACCEL = 0,
    TELEMETRY_REPORT_LINE_SENSOR,
    TELEMETRY_REPORT_OLED,
    TELEMETRY_REPORT_CAN,
    TELEMETRY_REPORT_SYSTEM,
    TELEMETRY_REPORT_COUNT
} Telemetry_ReportStep_t;

static Telemetry_ReportStep_t G_telemetry_report_step;

/** @brief Report one module per invocation to limit DMA queue pressure. */
static int telemetry_report_task(void)
{
    int ret;

    switch (G_telemetry_report_step) {
        case TELEMETRY_REPORT_ACCEL:
            ret = Debug_Log(LOG_INFO, "ACC",
                            "st=%s cal=%u/%u raw=%.1f,%.1f,%.1fmg off=%.1f,%.1fmg filt=%.3f,%.3fmps2 fwd=%.3fmps2 ff=%.2fdeg req=%.2fdeg pipe=%.2fdeg sat=%u seq=%lu valid=%u",
                            AccelProcessor_StateName(G_accel_status.state),
                            (unsigned int)G_accel_status.calibration_samples,
                            (unsigned int)G_accel_status.calibration_target,
                            G_accel_output.raw_x_mg, G_accel_output.raw_y_mg,
                            G_accel_output.raw_z_mg,
                            G_accel_status.offset_x_mg, G_accel_status.offset_y_mg,
                            G_accel_output.filtered_x_mps2,
                            G_accel_output.filtered_y_mps2,
#if APP_CAN_ENABLED && APP_QD4310_ENABLED
                            G_rocker_forward_accel_mps2,
                            G_rocker_feedforward_rad * 57.29577951308232f,
                            G_rocker_pipe_request_rad * 57.29577951308232f,
                            G_rocker_pipe_command_rad * 57.29577951308232f,
                            G_rocker_pipe_saturated ? 1U : 0U,
#else
                            0.0f, 0.0f, 0.0f, 0.0f, 0U,
#endif
                            G_accel_output.sequence,
                            G_accel_output.valid ? 1U : 0U);
            break;

        case TELEMETRY_REPORT_LINE_SENSOR: {
            LineSensor_Data_t data;

            ret = LineSensor_GetData(&data);
            if (ret == ERR_BUSY) {
                ret = Debug_Log(LOG_INFO, "LINE", "waiting for first frame");
                break;
            }
            if (ret != ERR_OK) {
                ret = Debug_Log(LOG_WARN, "LINE", "data unavailable, err=%d", ret);
                break;
            }
            ret = Debug_Log(LOG_INFO, "LINE",
                            "seq=%lu raw=%u,%u,%u,%u,%u,%u,%u,%u mask=0x%02X pos=%d st=%u drop=%lu",
                            data.sequence,
                            (unsigned int)data.raw[0], (unsigned int)data.raw[1],
                            (unsigned int)data.raw[2], (unsigned int)data.raw[3],
                            (unsigned int)data.raw[4], (unsigned int)data.raw[5],
                            (unsigned int)data.raw[6], (unsigned int)data.raw[7],
                            (unsigned int)data.digital_mask,
                            (int)data.position_0p1_mm,
                            (unsigned int)data.status,
                            data.dropped_frames);
            break;
        }

        case TELEMETRY_REPORT_OLED:
            ret = Debug_Log(LOG_INFO, "OLED", "state=%s",
                            G_oled_degraded ? "degraded" : "active");
            break;

        case TELEMETRY_REPORT_CAN:
#if APP_CAN_ENABLED
        {
            BSP_CAN_Status_t status;

            ret = BSP_CAN_GetStatus(&status);
            if (ret != ERR_OK) {
                ret = Debug_Log(LOG_WARN, "CAN", "status unavailable, err=%d", ret);
                break;
            }
            ret = Debug_Log(LOG_INFO, "CAN",
                            "tx=%lu rx=%lu txov=%lu rxov=%lu busoff=%lu rec=%lu",
                            status.tx_count, status.rx_count,
                            status.tx_overflow_count, status.rx_overflow_count,
                            status.bus_off_count, status.recovered_count);
            break;
        }
#else
            ret = Debug_Log(LOG_INFO, "CAN", "enabled=0");
            break;
#endif

        case TELEMETRY_REPORT_SYSTEM: {
            uint32_t overrun_count;
            uint32_t tick_missed;
            uint32_t task_count;

            AppScheduler_GetStats(&overrun_count, &tick_missed, &task_count);
            ret = Debug_Log(LOG_INFO, "SYS",
                            "uptime=%lums overrun=%lu missed=%lu tasks=%lu",
                            AppTick_Get(), overrun_count, tick_missed, task_count);
            break;
        }

        default:
            G_telemetry_report_step = TELEMETRY_REPORT_ACCEL;
            ret = ERR_OK;
            break;
    }

    G_telemetry_report_step = (Telemetry_ReportStep_t)
        (((uint32_t)G_telemetry_report_step + 1U) %
         (uint32_t)TELEMETRY_REPORT_COUNT);
    return ret;
}
#endif

/** @brief Degrade the non-critical display without starving sensor tasks. */
static int degrade_oled(int error_code)
{
    if (error_code == ERR_OK) return ERR_PARAM;
    if (!G_oled_degraded) {
        G_oled_degraded = true;
        (void)Debug_Log(LOG_ERROR, "OLED", "Display degraded, err=%d", error_code);
    }
    return ERR_OK;
}

/** @brief Advance one non-blocking OLED transfer state. */
static int oled_service_task(void)
{
    int ret;

    if (G_oled_degraded) return ERR_OK;
    ret = Oled_Service();
    return (ret == ERR_OK) ? ERR_OK : degrade_oled(ret);
}

/** @brief Map line processing state to the display contract. */
static int map_line_status(LineSensor_Status_t status,
                           Oled_LineStatus_t *display_status)
{
    if (display_status == NULL) return ERR_PARAM;

    switch (status) {
        case LINE_SENSOR_STATUS_CALIBRATION_INVALID:
            *display_status = OLED_LINE_STATUS_CALIBRATION_INVALID;
            break;
        case LINE_SENSOR_STATUS_VALID:
            *display_status = OLED_LINE_STATUS_VALID;
            break;
        case LINE_SENSOR_STATUS_LOST:
            *display_status = OLED_LINE_STATUS_LOST;
            break;
        case LINE_SENSOR_STATUS_WIDE_LINE:
            *display_status = OLED_LINE_STATUS_WIDE_LINE;
            break;
        case LINE_SENSOR_STATUS_STALE:
            *display_status = OLED_LINE_STATUS_STALE;
            break;
        case LINE_SENSOR_STATUS_HARDWARE_FAULT:
            *display_status = OLED_LINE_STATUS_HARDWARE_FAULT;
            break;
        default:
            return ERR_RANGE;
    }
    return ERR_OK;
}

/** Map acceleration processor state to the display contract. */
static Oled_AccelState_t map_accel_state(AccelProcessor_State_t state)
{
    switch (state) {
        case ACCEL_PROCESSOR_SETTLING: return OLED_ACCEL_SETTLING;
        case ACCEL_PROCESSOR_CALIBRATING: return OLED_ACCEL_CALIBRATING;
        case ACCEL_PROCESSOR_READY: return OLED_ACCEL_READY;
        case ACCEL_PROCESSOR_DEGRADED: return OLED_ACCEL_FAULT;
        case ACCEL_PROCESSOR_OFF:
        default: return OLED_ACCEL_OFF;
    }
}

/** Render filtered acceleration and line sensor snapshots to the OLED. */
static int oled_display_task(void)
{
    Oled_SensorData_t display_data = {0};
    LineSensor_Data_t line_data;
    LineFollower_State_t line_follower_state;
    uint32_t race_elapsed_ms;
    uint32_t race_second;
    bool race_finished;
    static uint32_t last_race_second = UINT32_MAX;
    static bool last_race_finished = false;
    /* 菜单/其他画面抢占期间置位，退出后强制重绘比赛帧。 */
    static bool race_frame_stale = true;
    uint8_t channel;
    int ret;

    if (G_oled_degraded) return ERR_OK;
    if (Menu_OwnsDisplay()) {
        race_frame_stale = true;
        return ERR_OK;
    }

    /* Q1 比赛期间独占显示：大字正计时，到达终点后冻结。计时内容 1Hz 才
     * 变化，同秒跳过重绘，避免每 100ms 全帧刷新空耗 I2C 总线。 */
    if ((LineFollower_GetState(&line_follower_state) == ERR_OK) &&
        ((line_follower_state == LINE_FOLLOWER_STARTUP) ||
         (line_follower_state == LINE_FOLLOWER_FOLLOWING) ||
         (line_follower_state == LINE_FOLLOWER_FINISHED)) &&
        (LineFollower_GetRaceTimer(&race_elapsed_ms) == ERR_OK)) {
        race_second = race_elapsed_ms / 1000U;
        race_finished = (line_follower_state == LINE_FOLLOWER_FINISHED);
        if (!race_frame_stale && (race_second == last_race_second) &&
            (race_finished == last_race_finished)) {
            return ERR_OK;
        }
        race_frame_stale = false;
        last_race_second = race_second;
        last_race_finished = race_finished;
        ret = Oled_ShowRaceTimer(race_elapsed_ms, race_finished);
        if (ret == ERR_BUSY) return ERR_OK;
        return (ret == ERR_OK) ? ERR_OK : degrade_oled(ret);
    }

    ret = LineSensor_GetData(&line_data);
    if (ret == ERR_BUSY) return ERR_OK;
    if (ret != ERR_OK) return ret;
    display_data.accel_x_mps2 = G_accel_output.filtered_x_mps2;
    display_data.accel_y_mps2 = G_accel_output.filtered_y_mps2;
    if (G_accel_status.calibration_target > 0U) {
        display_data.accel_calibration_permille = (uint16_t)
            (((uint32_t)G_accel_status.calibration_samples * 1000U) /
             G_accel_status.calibration_target);
    }
    display_data.accel_state = map_accel_state(G_accel_status.state);
    for (channel = 0U; channel < LINE_SENSOR_CHANNEL_COUNT; channel++) {
        display_data.line_raw[channel] = line_data.raw[channel];
    }
    display_data.line_sequence = line_data.sequence;
    display_data.line_position_0p1_mm = line_data.position_0p1_mm;
    display_data.line_mask = line_data.digital_mask;
    ret = map_line_status(line_data.status, &display_data.line_status);
    if (ret != ERR_OK) return ret;
    ret = Oled_ShowSensorData(&display_data);
    if (ret == ERR_BUSY) return ERR_OK;
    return (ret == ERR_OK) ? ERR_OK : degrade_oled(ret);
}


#if APP_CAN_ENABLED && APP_QD4310_ENABLED
static int rocker_compute_motor_target(uint16_t *target_mrad)
{
    float forward_accel_mps2;
    float pipe_angle_cmd_rad;

    if (target_mrad == NULL) return ERR_PARAM;
    if (!G_accel_output.valid) return ERR_BUSY;
    if ((AppTick_Get() - G_accel_output.timestamp_ms) >
        ACCEL_CONTROL_MAX_AGE_MS) {
        return ERR_TIMEOUT;
    }

#if ROCKER_FORWARD_ACCEL_AXIS == 0U
    forward_accel_mps2 = G_accel_output.filtered_x_mps2;
#else
    forward_accel_mps2 = G_accel_output.filtered_y_mps2;
#endif
    forward_accel_mps2 *= (float)ROCKER_FORWARD_ACCEL_SIGN;
    forward_accel_mps2 =
        rocker_apply_continuous_accel_deadband(forward_accel_mps2);

    G_rocker_forward_accel_mps2 = forward_accel_mps2;
    G_rocker_feedforward_rad =
        RockerKinematics_ForwardAccelToBallCompensationRad(
            forward_accel_mps2);
    G_rocker_pipe_request_rad =
        ROCKER_PIPE_ANGLE_SP_RAD + G_rocker_feedforward_rad +
        ROCKER_PIPE_ANGLE_TRIM_RAD;
    pipe_angle_cmd_rad = RockerKinematics_ClampPipeAngleRad(
        G_rocker_pipe_request_rad);
    G_rocker_pipe_command_rad = pipe_angle_cmd_rad;
    G_rocker_pipe_saturated =
        (pipe_angle_cmd_rad != G_rocker_pipe_request_rad);
    *target_mrad =
        RockerKinematics_PipeAngleToMotorMilliRad(pipe_angle_cmd_rad);
    return ERR_OK;
}

static void rocker_startup_fail(AppQdControl_Fault_t fault, int32_t detail)
{
    if (G_rocker_startup.state == APP_QD_CONTROL_STATE_FAULT) return;

    G_rocker_startup.state = APP_QD_CONTROL_STATE_FAULT;
    G_rocker_startup.fault = fault;
    (void)BSP_QD4310_EmergencyStop();
    (void)Debug_Log(LOG_ERROR, "QD4310",
                    "Safe startup fault=%u detail=%ld; actuator disabled",
                    (unsigned int)fault, (long)detail);
}

int AppQdControl_GetStatus(AppQdControl_Status_t *status)
{
    if (status == NULL) return ERR_PARAM;

    status->available = G_qd4310_ready;
    status->restart_pending = G_qd_restart_requested;
    status->state = G_rocker_startup.state;
    status->fault = G_rocker_startup.fault;
    return ERR_OK;
}

int AppQdControl_RequestRestart(void)
{
    int ret;

    if (!G_qd4310_ready) return ERR_NOT_INIT;

    ret = BSP_QD4310_Disarm();
    if (ret != ERR_OK) return ret;

    G_qd_restart_requested = true;
    G_qd_last_clear_error_tick = 0U;
    (void)Debug_Log(LOG_INFO, "QD4310",
                    "Operator requested safe recovery and restart");
    return ERR_OK;
}

int AppQdControl_RequestStop(void)
{
    int ret;

    if (!G_qd4310_ready) return ERR_NOT_INIT;

    ret = BSP_QD4310_EmergencyStop();
    if (ret != ERR_OK) return ret;

    G_qd_restart_requested = false;
    G_qd_last_clear_error_tick = 0U;
    G_rocker_startup.state = APP_QD_CONTROL_STATE_FAULT;
    G_rocker_startup.fault = APP_QD_CONTROL_FAULT_USER_STOP;
    (void)Debug_Log(LOG_WARN, "QD4310",
                    "Operator emergency stop latched");
    return ERR_OK;
}

static bool rocker_startup_check_current(const BSP_QD4310_Status_t *status,
                                         uint32_t now)
{
    int32_t current_mA;
    uint32_t current_abs_mA;

    if ((status == NULL) || !status->enabled) {
        G_rocker_startup.overcurrent_active = false;
        return false;
    }

    current_mA = BSP_QD4310_CurrentRawToMilliamp(status->current_raw);
    current_abs_mA = (current_mA < 0) ?
        (uint32_t)(-current_mA) : (uint32_t)current_mA;

    if (current_abs_mA <= (uint32_t)ROCKER_STARTUP_MAX_CURRENT_MA) {
        G_rocker_startup.overcurrent_active = false;
        return false;
    }

    if (!G_rocker_startup.overcurrent_active) {
        G_rocker_startup.overcurrent_active = true;
        G_rocker_startup.overcurrent_start_tick = now;
        return false;
    }

    if (AppTick_CheckElapsed(G_rocker_startup.overcurrent_start_tick,
                             ROCKER_STARTUP_OVERCURRENT_TIME_MS)) {
        rocker_startup_fail(APP_QD_CONTROL_FAULT_OVERCURRENT, current_mA);
        return true;
    }
    return false;
}

/** Safely home the rocker, hand over to angle mode, then track attitude. */
static int rocker_control_task(void)
{
    BSP_QD4310_Status_t status;
    uint32_t now;
    uint32_t error_mrad;
    uint32_t elapsed_ms;
    uint16_t current_mrad;
    uint16_t motor_target_mrad;
    const uint16_t motor_zero_mrad = rocker_motor_zero_mrad();
    int32_t delta_mrad;
    int32_t target_delta_mrad;
    int32_t scaled_delta_mrad;
    int32_t speed_rpm;
    int16_t homing_speed_rpm;
    int ret;

    if (!G_qd4310_ready) return ERR_OK;

    now = AppTick_Get();
    ret = BSP_QD4310_GetStatus(&status);
    if (ret != ERR_OK) return ERR_OK;

    /* Recovery is deliberately asynchronous: first force disable, then clear
     * recoverable motor errors, and only restart after clean feedback confirms
     * the actuator is online and disabled. */
    if (G_qd_restart_requested) {
        if (status.armed || status.enabled) {
            (void)BSP_QD4310_Disarm();
            return ERR_OK;
        }
        if (!status.online) return ERR_OK;

        if (status.error_flags != 0U) {
            if ((G_qd_last_clear_error_tick == 0U) ||
                AppTick_CheckElapsed(G_qd_last_clear_error_tick, 250U)) {
                ret = BSP_QD4310_ClearError();
                if ((ret == ERR_OK) || (ret == ERR_BUSY)) {
                    G_qd_last_clear_error_tick = now;
                }
            }
            return ERR_OK;
        }

        /* Disarm also acknowledges a stale local safety latch once feedback
         * confirms that the physical actuator is disabled and error-free. */
        (void)BSP_QD4310_Disarm();
        rocker_startup_reset(now);
        G_qd_restart_requested = false;
        G_qd_last_clear_error_tick = 0U;
        (void)Debug_Log(LOG_INFO, "QD4310",
                        "Recovery complete; safe startup restarted");
        return ERR_OK;
    }

    if (status.safety_latched || (status.error_flags != 0U)) {
        if (G_rocker_startup.state != APP_QD_CONTROL_STATE_FAULT) {
            G_rocker_startup.state = APP_QD_CONTROL_STATE_FAULT;
            G_rocker_startup.fault = APP_QD_CONTROL_FAULT_ACTUATOR;
            (void)Debug_Log(LOG_ERROR, "QD4310",
                            "Actuator safety latched, stop=%u flags=0x%02X",
                            (unsigned int)status.stop_reason,
                            (unsigned int)status.error_flags);
        }
        return ERR_OK;
    }

    /* QD4310 归零与角度保持不依赖加速度计：accel 未就绪（上电标定中、
     * 循迹标定摆放震动导致样本重置）时照常执行，不失能。accel 数据
     * 就绪与否由 HANDOVER/RUNNING 的目标计算超时自然承接：无有效数据时
     * 命令不更新，QD 角度闭环自保持；就绪后自动接上前馈。 */
    if (!status.online) return ERR_OK;

    switch (G_rocker_startup.state) {
        case APP_QD_CONTROL_STATE_WAIT_READY:
            if (status.armed || status.enabled) {
                (void)BSP_QD4310_Disarm();
                return ERR_OK;
            }
            rocker_startup_enter(APP_QD_CONTROL_STATE_ARM_DELAY, now);
            (void)Debug_Log(LOG_INFO, "QD4310",
                            "Safe startup ready; arming in %u ms",
                            (unsigned int)ROCKER_STARTUP_USER_DELAY_MS);
            return ERR_OK;

        case APP_QD_CONTROL_STATE_ARM_DELAY:
            if (status.armed || status.enabled) {
                (void)BSP_QD4310_Disarm();
                return ERR_OK;
            }
            if (!AppTick_CheckElapsed(G_rocker_startup.state_enter_tick,
                                      ROCKER_STARTUP_USER_DELAY_MS)) {
                return ERR_OK;
            }

            ret = BSP_QD4310_SelfTest();
            if (ret != ERR_OK) return ERR_OK;

            current_mrad = BSP_QD4310_AngleRawToMilliRad(status.angle_raw);
            delta_mrad = rocker_shortest_delta_mrad(current_mrad, motor_zero_mrad);
            error_mrad = rocker_abs_mrad(delta_mrad);
            if (error_mrad > ROCKER_STARTUP_MAX_ERROR_MRAD) {
                rocker_startup_fail(APP_QD_CONTROL_FAULT_INITIAL_ANGLE,
                                     delta_mrad);
                return ERR_OK;
            }

            ret = BSP_QD4310_Arm();
            if (ret != ERR_OK) return ERR_OK;

            rocker_startup_enter(APP_QD_CONTROL_STATE_ZERO_CURRENT, now);
            (void)Debug_Log(LOG_INFO, "QD4310",
                            "Armed; applying zero current before homing");
            return ERR_OK;

        case APP_QD_CONTROL_STATE_ZERO_CURRENT:
            if (!status.armed) {
                rocker_startup_fail(APP_QD_CONTROL_FAULT_UNEXPECTED_DISARM, 0);
                return ERR_OK;
            }
            if (AppTick_CheckElapsed(G_rocker_startup.state_enter_tick,
                                     ROCKER_STARTUP_ENABLE_TIMEOUT_MS)) {
                rocker_startup_fail(APP_QD_CONTROL_FAULT_ENABLE_TIMEOUT,
                                     (int32_t)status.mode);
                return ERR_OK;
            }

            ret = BSP_QD4310_SetCurrentMilliamp(0);
            if (ret != ERR_OK) {
                rocker_startup_fail(APP_QD_CONTROL_FAULT_COMMAND, ret);
                return ERR_OK;
            }

            current_mrad = BSP_QD4310_AngleRawToMilliRad(status.angle_raw);
            delta_mrad = rocker_shortest_delta_mrad(current_mrad, motor_zero_mrad);
            error_mrad = rocker_abs_mrad(delta_mrad);
            if (error_mrad > ROCKER_STARTUP_MAX_ERROR_MRAD) {
                rocker_startup_fail(APP_QD_CONTROL_FAULT_INITIAL_ANGLE,
                                     delta_mrad);
                return ERR_OK;
            }

            speed_rpm = (int32_t)BSP_QD4310_SpeedRawToRpm(status.speed_raw);
            if (speed_rpm < 0) speed_rpm = -speed_rpm;
            if (status.enabled &&
                (status.mode == BSP_QD4310_MODE_CURRENT) &&
                (speed_rpm <= ROCKER_STARTUP_SETTLE_SPEED_RPM)) {
                if (!G_rocker_startup.settle_stable) {
                    G_rocker_startup.settle_stable = true;
                    G_rocker_startup.settle_stable_tick = now;
                } else if (AppTick_CheckElapsed(
                               G_rocker_startup.settle_stable_tick,
                               ROCKER_STARTUP_ZERO_CURRENT_HOLD_MS)) {
                    rocker_startup_enter(APP_QD_CONTROL_STATE_HOMING, now);
                    G_rocker_startup.homing_start_tick = now;
                    G_rocker_startup.last_progress_tick = now;
                    G_rocker_startup.best_error_mrad = error_mrad;
                    (void)Debug_Log(LOG_INFO, "QD4310",
                                    "Zero-current takeover complete; homing error=%ld mrad",
                                    (long)delta_mrad);
                }
            } else {
                G_rocker_startup.settle_stable = false;
            }
            return ERR_OK;

        case APP_QD_CONTROL_STATE_HOMING:
            if (!status.armed) {
                rocker_startup_fail(APP_QD_CONTROL_FAULT_UNEXPECTED_DISARM, 0);
                return ERR_OK;
            }
            if (rocker_startup_check_current(&status, now)) return ERR_OK;
            if (AppTick_CheckElapsed(G_rocker_startup.homing_start_tick,
                                     ROCKER_STARTUP_HOMING_TIMEOUT_MS)) {
                rocker_startup_fail(APP_QD_CONTROL_FAULT_HOMING_TIMEOUT, 0);
                return ERR_OK;
            }

            current_mrad = BSP_QD4310_AngleRawToMilliRad(status.angle_raw);
            delta_mrad = rocker_shortest_delta_mrad(current_mrad, motor_zero_mrad);
            error_mrad = rocker_abs_mrad(delta_mrad);
            if (error_mrad > ROCKER_STARTUP_MAX_ERROR_MRAD) {
                rocker_startup_fail(APP_QD_CONTROL_FAULT_WRONG_DIRECTION,
                                     delta_mrad);
                return ERR_OK;
            }

            if (error_mrad <= ROCKER_STARTUP_ZERO_TOLERANCE_MRAD) {
                ret = BSP_QD4310_SetLowSpeedRpm(0);
                if (ret != ERR_OK) {
                    rocker_startup_fail(APP_QD_CONTROL_FAULT_COMMAND, ret);
                    return ERR_OK;
                }
                rocker_startup_enter(APP_QD_CONTROL_STATE_SETTLING, now);
                (void)Debug_Log(LOG_INFO, "QD4310",
                                "Zero window reached; waiting for standstill");
                return ERR_OK;
            }

            if (error_mrad + ROCKER_STARTUP_MIN_PROGRESS_MRAD <=
                G_rocker_startup.best_error_mrad) {
                G_rocker_startup.best_error_mrad = error_mrad;
                G_rocker_startup.last_progress_tick = now;
            } else if (error_mrad >
                       G_rocker_startup.best_error_mrad +
                       ROCKER_STARTUP_WRONG_DIRECTION_MRAD) {
                rocker_startup_fail(APP_QD_CONTROL_FAULT_WRONG_DIRECTION,
                                     delta_mrad);
                return ERR_OK;
            } else if (status.enabled &&
                       AppTick_CheckElapsed(G_rocker_startup.last_progress_tick,
                                            ROCKER_STARTUP_PROGRESS_TIMEOUT_MS)) {
                rocker_startup_fail(APP_QD_CONTROL_FAULT_NO_PROGRESS,
                                     delta_mrad);
                return ERR_OK;
            }

            homing_speed_rpm = (delta_mrad > 0) ?
                (int16_t)ROCKER_STARTUP_LOW_SPEED_RPM :
                (int16_t)(-ROCKER_STARTUP_LOW_SPEED_RPM);
            homing_speed_rpm = (int16_t)(homing_speed_rpm *
                                         ROCKER_STARTUP_HOMING_DIRECTION);
            ret = BSP_QD4310_SetLowSpeedRpm(homing_speed_rpm);
            if (ret != ERR_OK) {
                rocker_startup_fail(APP_QD_CONTROL_FAULT_COMMAND, ret);
            }
            return ERR_OK;

        case APP_QD_CONTROL_STATE_SETTLING:
            if (!status.armed) {
                rocker_startup_fail(APP_QD_CONTROL_FAULT_UNEXPECTED_DISARM, 0);
                return ERR_OK;
            }
            if (rocker_startup_check_current(&status, now)) return ERR_OK;
            if (AppTick_CheckElapsed(G_rocker_startup.state_enter_tick,
                                     ROCKER_STARTUP_SETTLE_TIMEOUT_MS)) {
                rocker_startup_fail(APP_QD_CONTROL_FAULT_SETTLE_TIMEOUT, 0);
                return ERR_OK;
            }

            ret = BSP_QD4310_SetLowSpeedRpm(0);
            if (ret != ERR_OK) {
                rocker_startup_fail(APP_QD_CONTROL_FAULT_COMMAND, ret);
                return ERR_OK;
            }

            current_mrad = BSP_QD4310_AngleRawToMilliRad(status.angle_raw);
            delta_mrad = rocker_shortest_delta_mrad(current_mrad, motor_zero_mrad);
            error_mrad = rocker_abs_mrad(delta_mrad);
            if (error_mrad > ROCKER_STARTUP_ZERO_TOLERANCE_MRAD) {
                rocker_startup_enter(APP_QD_CONTROL_STATE_HOMING, now);
                G_rocker_startup.last_progress_tick = now;
                G_rocker_startup.best_error_mrad = error_mrad;
                return ERR_OK;
            }

            speed_rpm = (int32_t)BSP_QD4310_SpeedRawToRpm(status.speed_raw);
            if (speed_rpm < 0) speed_rpm = -speed_rpm;
            if (speed_rpm <= ROCKER_STARTUP_SETTLE_SPEED_RPM) {
                if (!G_rocker_startup.settle_stable) {
                    G_rocker_startup.settle_stable = true;
                    G_rocker_startup.settle_stable_tick = now;
                } else if (AppTick_CheckElapsed(
                               G_rocker_startup.settle_stable_tick,
                               ROCKER_STARTUP_SETTLE_TIME_MS)) {
                    ret = BSP_QD4310_SetAngleMilliRad(motor_zero_mrad);
                    if (ret != ERR_OK) {
                        rocker_startup_fail(APP_QD_CONTROL_FAULT_COMMAND, ret);
                        return ERR_OK;
                    }
                    rocker_startup_enter(APP_QD_CONTROL_STATE_HANDOVER, now);
                    (void)Debug_Log(LOG_INFO, "QD4310",
                                    "Software zero stable; angle handover starts");
                }
            } else {
                G_rocker_startup.settle_stable = false;
            }
            return ERR_OK;

        case APP_QD_CONTROL_STATE_HANDOVER:
            if (!status.armed) {
                rocker_startup_fail(APP_QD_CONTROL_FAULT_UNEXPECTED_DISARM, 0);
                return ERR_OK;
            }
            if (rocker_startup_check_current(&status, now)) return ERR_OK;

            ret = rocker_compute_motor_target(&motor_target_mrad);
            if (ret != ERR_OK) return ERR_OK;

            elapsed_ms = now - G_rocker_startup.state_enter_tick;
            if (elapsed_ms < ROCKER_STARTUP_ANGLE_HOLD_MS) {
                motor_target_mrad = motor_zero_mrad;
            } else if (elapsed_ms < (ROCKER_STARTUP_ANGLE_HOLD_MS +
                                    ROCKER_STARTUP_ANGLE_RAMP_MS)) {
                target_delta_mrad = rocker_shortest_delta_mrad(
                    motor_zero_mrad, motor_target_mrad);
                elapsed_ms -= ROCKER_STARTUP_ANGLE_HOLD_MS;
                scaled_delta_mrad = (target_delta_mrad * (int32_t)elapsed_ms) /
                                    (int32_t)ROCKER_STARTUP_ANGLE_RAMP_MS;
                motor_target_mrad = rocker_wrap_mrad(
                    (int32_t)motor_zero_mrad + scaled_delta_mrad);
            } else {
                rocker_motor_smoother_seed(motor_target_mrad, now);
                rocker_startup_enter(APP_QD_CONTROL_STATE_RUNNING, now);
                (void)Debug_Log(LOG_INFO, "QD4310",
                                "Safe startup complete; ball compensation active");
            }

            ret = BSP_QD4310_SetAngleMilliRad(motor_target_mrad);
            if (ret != ERR_OK) {
                rocker_startup_fail(APP_QD_CONTROL_FAULT_COMMAND, ret);
            }
            return ERR_OK;

        case APP_QD_CONTROL_STATE_RUNNING:
            ret = rocker_compute_motor_target(&motor_target_mrad);
            if (ret != ERR_OK) return ERR_OK;
            motor_target_mrad = rocker_smooth_motor_target(
                motor_target_mrad, now);
            ret = BSP_QD4310_SetAngleMilliRad(motor_target_mrad);
            if (ret != ERR_OK) {
                (void)Debug_Log(LOG_WARN, "QD4310",
                                "Angle command rejected, err=%d", ret);
            }
            return ERR_OK;

        case APP_QD_CONTROL_STATE_FAULT:
        default:
            return ERR_OK;
    }
}
#endif
#if APP_CAN_ENABLED
/** @brief Advance bounded CAN work without coupling CAN health to traction. */
static int can_service_task(void)
{
    if (!G_can_ready) return ERR_OK;
    (void)BSP_CAN_Service();
    return ERR_OK;
}

#if APP_QD4310_ENABLED
/** @brief Service the independent QD4310 balance actuator safely. */
static int qd4310_service_task(void)
{
    if (!G_qd4310_ready) return ERR_OK;
    (void)BSP_QD4310_Service();
    (void)rocker_control_task();
    return ERR_OK;
}
#endif
#endif

/** @brief Process the latest complete 8-channel line sensor frame. */
static int line_sensor_service_task(void)
{
    int ret = LineSensor_Service();
    if (ret == ERR_BUSY) return ERR_OK;
    return ret;
}

/** @brief Emit one bounded fragment of the selected calibration surface. */
#if LINE_SENSOR_BOOT_CALIBRATION_TARGET != 0U
static int report_line_sensor_calibration(const LineSensor_Calibration_t *calibration)
{
    if (calibration == NULL) return ERR_PARAM;
    const uint16_t *values;
    uint8_t index;
    int ret;

#if LINE_SENSOR_BOOT_CALIBRATION_TARGET == 1U
    values = calibration->background;
#else
    values = calibration->line;
#endif
    index = G_line_sensor_calibration_report_step;
    if (index >= LINE_SENSOR_CHANNEL_COUNT) return ERR_OK;
#if LINE_SENSOR_BOOT_CALIBRATION_TARGET == 1U
    ret = Debug_Printf("B%u=%u", (unsigned int)index + 1U,
                       (unsigned int)values[index]);
#else
    ret = Debug_Printf("L%u=%u", (unsigned int)index + 1U,
                       (unsigned int)values[index]);
#endif
    if (ret == ERR_OK) G_line_sensor_calibration_report_step++;
    return ret;
}
#endif

/** @brief Report deferred self-test and boot calibration results once. */
static int line_sensor_report_task(void)
{
    LineSensor_Calibration_t calibration;
    LineSensor_CalibrationState_t state;
    uint16_t sample_count;
    int ret;

    if (!G_line_sensor_self_test_reported) {
        ret = LineSensor_SelfTest();
        if (ret == ERR_BUSY) return ERR_OK;
        if (ret != ERR_OK) return ret;
        ret = Debug_Printf("LINE OK");
        if (ret == ERR_OK) G_line_sensor_self_test_reported = true;
        return ret;
    }
#if LINE_SENSOR_BOOT_CALIBRATION_TARGET != 0U
    ret = LineSensor_GetCalibrationState(&state, &sample_count);
    if (ret != ERR_OK) return ret;
    if ((state == LINE_SENSOR_CAL_STATE_COLLECTING_BACKGROUND) ||
        (state == LINE_SENSOR_CAL_STATE_COLLECTING_LINE)) return ERR_OK;
    if (state == LINE_SENSOR_CAL_STATE_FAULT) return ERR_FAULT;
    if (G_line_sensor_calibration_report_step < LINE_SENSOR_CHANNEL_COUNT) {
        ret = LineSensor_GetCalibration(&calibration);
        if (ret != ERR_OK) return ret;
        return report_line_sensor_calibration(&calibration);
    }
#else
    (void)calibration;
    (void)state;
    (void)sample_count;
#endif
    return ERR_OK;
}

/** @brief Execute one cycle of PD line-following control (200Hz). */
static int line_follower_service_task(void)
{
    /* Q1 循迹不再联动 QD4310：校准/调试循迹时其状态异常不得停止循迹。
     * QD4310 由 qd4310_service_task 独立管理。 */
    int ret = LineFollower_Service();

    if ((ret == ERR_BUSY) || (ret == ERR_STRATEGY) ||
        (ret == ERR_NOT_INIT)) {
        return ERR_OK;
    }
    return ret;
}

/** @brief Debounce and latch button edges (200Hz). */
static int button_service_task(void)
{
    return BSP_Button_Service();
}

/** @brief Advance one menu logic/render cycle (20Hz). */
static int menu_service_task(void)
{
    int ret = Menu_Service();
    if (ret == ERR_BUSY) return ERR_OK;
    return ret;
}

/** @brief Release line sensor resources in reverse initialization order. */
static int deinitialize_line_sensor(void)
{
    int module_ret = LineSensor_DeInit();
    int bsp_ret = BSP_LineSensor_DeInit();

    if ((module_ret != ERR_OK) && (module_ret != ERR_NOT_INIT)) {
        return module_ret;
    }
    if ((bsp_ret != ERR_OK) && (bsp_ret != ERR_NOT_INIT)) return bsp_ret;
    return ERR_OK;
}

/** @brief Initialize scanner, module, and optional boot calibration. */
static int initialize_line_sensor(void)
{
    int cleanup_ret;
    int ret = BSP_LineSensor_Init();
    if (ret != ERR_OK) return ret;
    ret = LineSensor_Init();
    if (ret != ERR_OK) {
        cleanup_ret = BSP_LineSensor_DeInit();
        return (cleanup_ret == ERR_OK) ? ret : cleanup_ret;
    }
#if LINE_SENSOR_BOOT_CALIBRATION_TARGET == 1U
    ret = LineSensor_StartCalibration(LINE_SENSOR_CALIBRATION_BACKGROUND);
#elif LINE_SENSOR_BOOT_CALIBRATION_TARGET == 2U
    ret = LineSensor_StartCalibration(LINE_SENSOR_CALIBRATION_LINE);
#elif LINE_SENSOR_BOOT_CALIBRATION_TARGET == 0U
    ret = ERR_OK;
#else
#error "LINE_SENSOR_BOOT_CALIBRATION_TARGET must be 0, 1, or 2"
#endif
    if (ret != ERR_OK) {
        cleanup_ret = deinitialize_line_sensor();
        return (cleanup_ret == ERR_OK) ? ret : cleanup_ret;
    }
    G_line_sensor_self_test_reported = false;
#if LINE_SENSOR_BOOT_CALIBRATION_TARGET != 0U
    G_line_sensor_calibration_report_step = 0U;
#endif
    return ERR_OK;
}

/** @brief   忙等待延时 (1ms/loop @ 80MHz)，用于外设冷启动。 */
static void coldstart_delay_ms(uint32_t ms)
{
    uint32_t i;
    for (i = 0U; i < ms; i++) {
        BSP_Delay_cycles(80000U);
    }
}

/** @brief   尝试记录模块初始化失败，不中断启动流程。
 *  @retval  true: 初始化成功
 *  @retval  false: 初始化失败，已记日志
 */
static bool try_init_module(const char *name, int (*init_fn)(void),
                            bool fatal)
{
    int ret = init_fn();
    if (ret == ERR_OK) return true;
    (void)Debug_Log(fatal ? LOG_FATAL : LOG_ERROR, name,
                    "Init failed, err=%d", ret);
    return false;
}

/** @brief Initialize buses, sensors, actuators, and BMI088 accel feed-forward.
 *
 * 初始化按依赖关系分为 5 个阶段，每阶段间有冷启动延时：
 *   Phase 1: 总线 (SPI/UART/I2C) + Debug — 致命
 *   Phase 2: 持久化存储 — 致命
 *   Phase 3: OLED display (non-critical; failure must not block CAN/QD4310)
 *   Phase 4: 传感器/执行器 — 非致命
 *   Phase 5: BMI088 acceleration-only feed-forward - non-critical
 */
static int initialize_sensor_stack(void)
{
    int ret;

    /* ============================================================
     * Phase 1: 总线与调试输出 (致命 — 无这些模块系统无法运行)
     * ============================================================ */
    ret = BSP_SPI_Init();
    if (ret != ERR_OK) return ret;
    coldstart_delay_ms(COLDSTART_SPI_MS);

    ret = BSP_UART_Init();
    if (ret != ERR_OK) return ret;

    ret = BSP_I2C_Init();
    if (ret != ERR_OK) return ret;
    coldstart_delay_ms(COLDSTART_I2C_MS);

    ret = Debug_Init();
    if (ret != ERR_OK) return ret;
    (void)Debug_Log(LOG_INFO, "SYS", "Phase 1 complete — buses up");

#if APP_CAN_ENABLED
    ret = BSP_CAN_Init();
    if (ret == ERR_OK) ret = BSP_CAN_SelfTest();
    if (ret != ERR_OK) {
        G_can_ready = false;
        (void)Debug_Log(LOG_ERROR, "CAN",
                        "Init failed, err=%d - balance actuator disabled", ret);
    } else {
        G_can_ready = true;
        (void)Debug_Log(LOG_INFO, "CAN", "Classic CAN 1Mbps initialized");
    }
#endif

    /* ============================================================
     * Phase 2: 持久化存储 (致命 — 标定数据对控制闭环至关重要)
     * ============================================================ */
    (void)NvStorage_Init();
    (void)Debug_Log(LOG_INFO, "SYS", "Phase 2 complete — storage ready");

    /* ============================================================
     * Phase 3: OLED display (non-critical; failure must not block CAN/QD4310)
     * ============================================================ */
    coldstart_delay_ms(COLDSTART_OLED_VDD_MS);
    G_oled_degraded = false;
    ret = Oled_Init();
    if (ret != ERR_OK) {
        /* OLED is a non-critical UI device. Do not stop CAN/QD4310 and the
         * motion stack merely because the display is absent or its I2C bus
         * is temporarily unavailable during power-up. */
        (void)Debug_Log(LOG_ERROR, "OLED",
                        "Blocking init failed, err=%d - display disabled",
                        ret);
        G_oled_degraded = true;
    } else {
        ret = Oled_SelfTest();
        if ((ret != ERR_OK) && (ret != ERR_BUSY)) {
            (void)Debug_Log(LOG_ERROR, "OLED", "SelfTest failed, err=%d", ret);
            (void)Oled_DeInit();
            G_oled_degraded = true;
        } else {
            (void)Debug_Log(LOG_INFO, "OLED",
                            "SSD1315 ready after blocking init");
        }
    }
    (void)Debug_Log(LOG_INFO, "SYS", "Phase 3 complete - display %s",
                    G_oled_degraded ? "degraded" : "up");

    /* ============================================================
     * Phase 4: 传感器与执行器 (非致命)
     * ============================================================ */
    ret = initialize_line_sensor();
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_ERROR, "LINE", "Init failed, err=%d — degraded", ret);
    } else {
        (void)Debug_Log(LOG_INFO, "LINE", "8-channel scanner scheduled at 500Hz");
    }
    coldstart_delay_ms(COLDSTART_LINE_SENSOR_MS);

    if (!try_init_module("MOTOR", BSP_Motor_Init, false)) {
        /* Motor 失败不阻塞启动, 但循迹将无法工作 */
    } else {
        (void)Debug_Log(LOG_INFO, "MOTOR", "TB6612 PWM 20kHz initialized");
    }
    coldstart_delay_ms(COLDSTART_MOTOR_MS);

#if APP_CAN_ENABLED && APP_QD4310_ENABLED
    if (!G_can_ready) {
        G_qd4310_ready = false;
        (void)Debug_Log(LOG_WARN, "QD4310",
                        "Skipped because CAN is unavailable");
    } else if (!try_init_module("QD4310", BSP_QD4310_Init, false)) {
        G_qd4310_ready = false;
    } else {
        G_qd4310_ready = true;
        /* Always perform one disarmed recovery pass at boot. A QD4310 may
         * retain a NO MOVE or other recoverable error from the previous run;
         * clearing it here must happen before the safe homing sequence. */
        G_qd_restart_requested = true;
        G_qd_last_clear_error_tick = 0U;
        rocker_startup_reset(AppTick_Get());
        (void)Debug_Log(LOG_INFO, "QD4310",
                        "Balance actuator node %u initialized; boot recovery pending",
                        (unsigned int)QD4310_NODE_ID);
    }
#endif

    if (!try_init_module("BTN", BSP_Button_Init, false)) {
        /* 按键失败不阻塞启动, 但菜单将无法操作 */
    }

    if (!try_init_module("MENU", Menu_Init, false)) {
        /* 菜单失败不阻塞启动 */
    } else {
        (void)Debug_Log(LOG_INFO, "MENU", "4-button menu ready");
    }

    (void)Debug_Log(LOG_INFO, "SYS", "Phase 4 complete — sensors/actuators up");

    /* ============================================================
     * Phase 5: BMI088 accelerometer-only mode (non-critical)
     * ============================================================ */
    ret = Imu_InitAccelOnly();
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_ERROR, "IMU",
                        "Accel-only init failed, err=%d - degraded", ret);
        G_imu_ready = false;
        G_accel_status.state = ACCEL_PROCESSOR_DEGRADED;
        G_accel_status.last_error = ret;
        (void)Debug_Log(LOG_INFO, "SYS", "Phase 5 skipped - accel unavailable");
        return ERR_OK;
    }

    ret = Imu_AccelSelfTest();
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_WARN, "IMU", "Accel self-test failed, err=%d", ret);
        G_imu_ready = false;
        G_accel_status.state = ACCEL_PROCESSOR_DEGRADED;
        G_accel_status.last_error = ret;
        return ERR_OK;
    }

    ret = AccelProcessor_Init(AppTick_Get());
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_WARN, "ACC", "Processor init failed, err=%d", ret);
        G_imu_ready = false;
        G_accel_status.state = ACCEL_PROCESSOR_DEGRADED;
        G_accel_status.last_error = ret;
        return ERR_OK;
    }
    G_imu_ready = true;
    (void)AccelProcessor_GetStatus(&G_accel_status);
    G_accel_reported_state = ACCEL_PROCESSOR_OFF;
    (void)Debug_Log(LOG_INFO, "IMU",
                    "BMI088 accel-only: +/-6g, 400Hz, gyro suspended");
    (void)Debug_Log(LOG_INFO, "ACC",
                    "Boot calibration: settle %ums + %u stationary samples, fc=%.1fHz",
                    (unsigned int)ACCEL_SETTLING_TIME_MS,
                    (unsigned int)ACCEL_CALIBRATION_SAMPLE_COUNT,
                    G_accel_status.cutoff_hz);
    (void)Debug_Log(LOG_INFO, "SYS", "Phase 5 complete - accel pipeline active");

    return ERR_OK;
}

/** @brief 初始化调度器并注册当前周期任务。 */
static int initialize_scheduler(void)
{
    int ret = AppScheduler_Init();
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_FATAL, "SCHED", "Init failed, err=%d", ret);
        return ret;
    }
    ret = AppScheduler_RegisterTask("Accel", accel_service_task,
                                    ACCEL_SERVICE_PERIOD_MS, 0, 150);
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_ERROR, "SCHED", "Register Accel failed, err=%d", ret);
        return ret;
    }
    ret = AppScheduler_RegisterTask("OLED_Service", oled_service_task,
                                    OLED_SERVICE_PERIOD_MS, 0, 100);
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_ERROR, "SCHED", "Register OLED_Service failed, err=%d", ret);
        return ret;
    }
    ret = AppScheduler_RegisterTask("OLED_Display", oled_display_task,
                                    OLED_REFRESH_PERIOD_MS, 10, 300);
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_ERROR, "SCHED", "Register OLED_Display failed, err=%d", ret);
        return ret;
    }
#if APP_CAN_ENABLED
    ret = AppScheduler_RegisterTask("CAN_Service", can_service_task,
                                    CAN_SERVICE_PERIOD_MS, 0, 100);
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_ERROR, "SCHED", "Register CAN_Service failed, err=%d", ret);
        return ret;
    }
#if APP_QD4310_ENABLED
    ret = AppScheduler_RegisterTask("QD4310_Service", qd4310_service_task,
                                    QD4310_SERVICE_PERIOD_MS, 0, 150);
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_ERROR, "SCHED",
                        "Register QD4310_Service failed, err=%d", ret);
        return ret;
    }
#endif
#endif
    ret = AppScheduler_RegisterTask("LineSensor", line_sensor_service_task,
                                    LINE_SENSOR_SERVICE_PERIOD_MS, 0, 100);
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_ERROR, "SCHED", "Register LineSensor failed, err=%d", ret);
        return ret;
    }
    ret = AppScheduler_RegisterTask("LineFollower", line_follower_service_task,
                                    LINE_FOLLOWER_SERVICE_PERIOD_MS, 1, 200);
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_ERROR, "SCHED", "Register LineFollower failed, err=%d", ret);
        return ret;
    }
    ret = AppScheduler_RegisterTask("Button", button_service_task,
                                    BUTTON_SERVICE_PERIOD_MS, 0, 50);
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_ERROR, "SCHED", "Register Button failed, err=%d", ret);
        return ret;
    }
    ret = AppScheduler_RegisterTask("Menu", menu_service_task,
                                    MENU_SERVICE_PERIOD_MS, 2, 5000);
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_ERROR, "SCHED", "Register Menu failed, err=%d", ret);
        return ret;
    }
    ret = AppScheduler_RegisterTask("LineReport", line_sensor_report_task,
                                    LINE_SENSOR_CALIBRATION_REPORT_PERIOD_MS,
                                    5, 1000);
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_ERROR, "SCHED", "Register LineReport failed, err=%d", ret);
        return ret;
    }
#if APP_UART_TELEMETRY_ENABLED
    G_telemetry_report_step = TELEMETRY_REPORT_ACCEL;
    ret = AppScheduler_RegisterTask("Telemetry", telemetry_report_task,
                                    APP_UART_TELEMETRY_STEP_PERIOD_MS,
                                    20, 12000);
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_ERROR, "SCHED", "Register Telemetry failed, err=%d", ret);
        return ret;
    }
#endif
    return ERR_OK;
}

/** @brief 对调度器告警做限频输出。 */
static int report_scheduler_result(int scheduler_result)
{
    static uint32_t overrun_silent = 0U;

    if (scheduler_result == ERR_OVERRUN) {
        overrun_silent++;
        if (overrun_silent >= OVERRUN_LOG_INTERVAL) {
            uint32_t total;
            uint32_t missed;
            AppScheduler_GetStats(&total, &missed, NULL);
            overrun_silent = 0U;
            return Debug_Log(LOG_WARN, "SCHED",
                             "Tick overrun: %lu total, %lu missed",
                             total, missed);
        }
    } else if (scheduler_result == ERR_FAULT) {
        const char *fault_name;
        int fault_error;
        int ret = AppScheduler_GetFaultInfo(&fault_name, &fault_error, NULL);
        if (ret != ERR_OK) {
            return ret;
        }
        return Debug_Log(LOG_ERROR, "SCHED",
                         "Task '%s' failed consecutively, err=%d",
                         fault_name, fault_error);
    }
    return ERR_OK;
}

/** @brief 初始化固件并持续运行合作式调度器。 */
int main(void)
{
    int ret;

    SYSCFG_DL_init();
    ret = AppTick_Init();
#ifdef INCLUDE_TESTS
    if (ret == ERR_OK) ret = Test_LineSensor_RunAll();
    if (ret == ERR_OK) ret = Test_Oled_RunAll();
#endif
    if (ret == ERR_OK) ret = initialize_sensor_stack();
    if (ret == ERR_OK) ret = initialize_scheduler();
    if (ret != ERR_OK) {
        while (1) { __BKPT(0); }
    }
    (void)Debug_Log(LOG_INFO, "SYS", "Scheduler started, entering main loop");

    while (1) {
        ret = AppScheduler_Run();
        if (ret != ERR_OK) {
            (void)report_scheduler_result(ret);
        }
    }
}
