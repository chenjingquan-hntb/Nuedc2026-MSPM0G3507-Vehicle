/**
 * @file    motor_speed.c
 * @brief   Dual brushed-motor encoder speed controller
 * @version 1.0
 * @date    2026-07-24
 */

#include "motor_speed.h"

#include <limits.h>
#include <stddef.h>
#include <stdint.h>

#include "BSP/bsp_tb6612.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "System/sys_event.h"
#include "System/sys_time.h"

#define MOTOR_SPEED_EVENT_COMMAND_STALE  1U
#define MOTOR_SPEED_EVENT_ENCODER_STALE  2U
#define MOTOR_SPEED_EVENT_OUTPUT_FAULT   3U

typedef struct {
    int64_t pending_count;
    uint32_t last_encoder_ms;
    bool speed_initialized;
} MotorSpeed_AxisContext_t;

static MotorSpeed_AxisContext_t G_motor_context[MOTOR_SPEED_AXIS_COUNT];
static MotorSpeed_Status_t G_motor_status;
static uint32_t G_motor_initialized_ms;

static int clamp_int32(int64_t value, int32_t minimum, int32_t maximum,
                       int32_t *result)
{
    if (result == NULL) return ERR_PARAM;
    if (minimum > maximum) return ERR_RANGE;
    if (value < minimum) *result = minimum;
    else if (value > maximum) *result = maximum;
    else *result = (int32_t)value;
    return ERR_OK;
}

static int decode_signed_value(const Event_t *event, int32_t *result)
{
    uint32_t value;

    if ((event == NULL) || (result == NULL)) return ERR_PARAM;
    if (event->payload_length < sizeof(uint32_t)) return ERR_COMM_PARSE;
    value = (uint32_t)event->payload[0] |
        ((uint32_t)event->payload[1] << 8U) |
        ((uint32_t)event->payload[2] << 16U) |
        ((uint32_t)event->payload[3] << 24U);
    if (value <= (uint32_t)INT32_MAX) *result = (int32_t)value;
    else *result = (int32_t)((int64_t)value - 4294967296LL);
    return ERR_OK;
}

static int record_encoder_event(MotorSpeed_Axis_t axis,
                                const Event_t *event)
{
    int32_t delta_count;
    int ret;

    if (event == NULL) return ERR_PARAM;
    if (axis >= MOTOR_SPEED_AXIS_COUNT) return ERR_RANGE;
    if (!G_motor_status.initialized) return ERR_NOT_INIT;
    ret = decode_signed_value(event, &delta_count);
    if (ret != ERR_OK) return ret;
    G_motor_context[axis].pending_count += delta_count;
    G_motor_context[axis].last_encoder_ms = event->timestamp_ms;
    G_motor_status.axis[axis].encoder_sequence++;
    G_motor_status.axis[axis].encoder_seen = true;
    return ERR_OK;
}

static void handle_left_encoder(const Event_t *event)
{
    (void)record_encoder_event(MOTOR_SPEED_AXIS_LEFT, event);
}

static void handle_right_encoder(const Event_t *event)
{
    (void)record_encoder_event(MOTOR_SPEED_AXIS_RIGHT, event);
}

static int filter_speed(int32_t previous, int32_t raw, bool first_sample,
                        int32_t *filtered)
{
    int64_t difference;
    int64_t result;

    if (filtered == NULL) return ERR_PARAM;
    if (first_sample) {
        *filtered = raw;
        return ERR_OK;
    }
    difference = ((int64_t)raw - previous) * MOTOR_SPEED_FILTER_ALPHA_Q15;
    result = (int64_t)previous + (difference / 32768LL);
    return clamp_int32(result, INT32_MIN, INT32_MAX, filtered);
}

static int update_measurement(MotorSpeed_Axis_t axis, uint32_t elapsed_ms)
{
    MotorSpeed_AxisStatus_t *status;
    int64_t raw_speed;
    int ret;

    if (axis >= MOTOR_SPEED_AXIS_COUNT) return ERR_RANGE;
    if (elapsed_ms == 0U) return ERR_RANGE;
    status = &G_motor_status.axis[axis];
    raw_speed = (G_motor_context[axis].pending_count * 1000LL) /
                (int64_t)elapsed_ms;
    ret = clamp_int32(raw_speed, INT32_MIN, INT32_MAX,
                      &status->raw_speed_cps);
    if (ret != ERR_OK) return ret;
    ret = filter_speed(status->measured_speed_cps, status->raw_speed_cps,
                       !G_motor_context[axis].speed_initialized,
                       &status->measured_speed_cps);
    if (ret != ERR_OK) return ret;
    if (status->encoder_seen) G_motor_context[axis].speed_initialized = true;
    G_motor_context[axis].pending_count = 0;
    return ERR_OK;
}

static int move_toward(int32_t current, int32_t target, int32_t maximum_step,
                       int32_t *result)
{
    int64_t difference;

    if (result == NULL) return ERR_PARAM;
    if (maximum_step <= 0) return ERR_RANGE;
    difference = (int64_t)target - current;
    if (difference > maximum_step) *result = current + maximum_step;
    else if (difference < -maximum_step) *result = current - maximum_step;
    else *result = target;
    return ERR_OK;
}

static int update_ramped_target(MotorSpeed_Axis_t axis, uint32_t elapsed_ms)
{
    MotorSpeed_AxisStatus_t *status;
    int32_t ramp_goal;
    int32_t maximum_step;
    int64_t step;

    if (axis >= MOTOR_SPEED_AXIS_COUNT) return ERR_RANGE;
    if (elapsed_ms == 0U) return ERR_RANGE;
    status = &G_motor_status.axis[axis];
    ramp_goal = status->requested_target_cps;
    step = ((int64_t)MOTOR_SPEED_TARGET_RAMP_COUNTS_PER_S2 * elapsed_ms) /
           1000LL;
    if (step < 1LL) step = 1LL;
    if (step > INT32_MAX) step = INT32_MAX;
    maximum_step = (int32_t)step;
    if (((status->ramped_target_cps > 0) && (ramp_goal < 0)) ||
        ((status->ramped_target_cps < 0) && (ramp_goal > 0))) {
        ramp_goal = 0;
    }
    return move_toward(status->ramped_target_cps, ramp_goal, maximum_step,
                       &status->ramped_target_cps);
}

static int calculate_output(MotorSpeed_Axis_t axis, uint32_t elapsed_ms)
{
    MotorSpeed_AxisStatus_t *status;
    int64_t error;
    int64_t proportional;
    int64_t integral_delta;
    int64_t unsaturated;
    int32_t integral_candidate;
    int32_t output;
    int ret;

    if (axis >= MOTOR_SPEED_AXIS_COUNT) return ERR_RANGE;
    if (elapsed_ms == 0U) return ERR_RANGE;
    status = &G_motor_status.axis[axis];
    error = (int64_t)status->ramped_target_cps - status->measured_speed_cps;
    proportional = (error * MOTOR_SPEED_KP_Q10) / 1024LL;
    integral_delta = (error * MOTOR_SPEED_KI_Q10_PER_S * elapsed_ms) /
                     1024000LL;
    ret = clamp_int32((int64_t)status->integral_permyriad + integral_delta,
                      -MOTOR_SPEED_INTEGRAL_LIMIT_PERMYRIAD,
                      MOTOR_SPEED_INTEGRAL_LIMIT_PERMYRIAD,
                      &integral_candidate);
    if (ret != ERR_OK) return ret;
    unsaturated = proportional + integral_candidate;
    if (((unsaturated > MOTOR_SPEED_OUTPUT_MAX_PERMYRIAD) && (error > 0)) ||
        ((unsaturated < -MOTOR_SPEED_OUTPUT_MAX_PERMYRIAD) && (error < 0))) {
        integral_candidate = status->integral_permyriad;
        unsaturated = proportional + integral_candidate;
    }
    ret = clamp_int32(unsaturated, -MOTOR_SPEED_OUTPUT_MAX_PERMYRIAD,
                      MOTOR_SPEED_OUTPUT_MAX_PERMYRIAD, &output);
    if (ret != ERR_OK) return ret;
    status->integral_permyriad = integral_candidate;
    status->output_permyriad = (int16_t)output;
    return ERR_OK;
}

static int apply_reversal_guard(MotorSpeed_Axis_t axis)
{
    MotorSpeed_AxisStatus_t *status;
    bool opposite_motion;

    if (axis >= MOTOR_SPEED_AXIS_COUNT) return ERR_RANGE;
    status = &G_motor_status.axis[axis];
    opposite_motion =
        ((status->output_permyriad > 0) &&
         (status->measured_speed_cps < -MOTOR_SPEED_REVERSAL_THRESHOLD_CPS)) ||
        ((status->output_permyriad < 0) &&
         (status->measured_speed_cps > MOTOR_SPEED_REVERSAL_THRESHOLD_CPS));
    status->reversal_blocked = opposite_motion;
    if (opposite_motion) {
        status->output_permyriad = 0;
        status->integral_permyriad = 0;
    }
    if ((status->requested_target_cps == 0) &&
        (status->measured_speed_cps <= MOTOR_SPEED_ZERO_SPEED_THRESHOLD_CPS) &&
        (status->measured_speed_cps >= -MOTOR_SPEED_ZERO_SPEED_THRESHOLD_CPS)) {
        status->integral_permyriad = 0;
        status->output_permyriad = 0;
    }
    return ERR_OK;
}

static int clear_control_state(void)
{
    uint8_t axis;

    for (axis = 0U; axis < MOTOR_SPEED_AXIS_COUNT; axis++) {
        G_motor_status.axis[axis].requested_target_cps = 0;
        G_motor_status.axis[axis].ramped_target_cps = 0;
        G_motor_status.axis[axis].integral_permyriad = 0;
        G_motor_status.axis[axis].output_permyriad = 0;
        G_motor_status.axis[axis].reversal_blocked = false;
    }
    G_motor_status.outputs_enabled = false;
    return ERR_OK;
}

static int force_safe_outputs(void)
{
    int stop_ret = BSP_Tb6612_Stop(BSP_TB6612_STOP_COAST);
    int standby_ret = BSP_Tb6612_SetStandby(false);

    (void)clear_control_state();
    if (stop_ret != ERR_OK) return stop_ret;
    return standby_ret;
}

static int publish_motor_event(Event_ID_t id, MotorSpeed_Axis_t axis,
                               uint16_t detail)
{
    uint32_t reason;

    if (id >= EVENT_ID_COUNT) return ERR_RANGE;
    if (axis > MOTOR_SPEED_AXIS_COUNT) return ERR_RANGE;
    reason = ((uint32_t)axis << 16U) | detail;
    return Event_PublishValue(id, reason);
}

static int fail_with_safe_outputs(int error_code)
{
    int safe_ret;

    if (error_code == ERR_OK) return ERR_PARAM;
    safe_ret = force_safe_outputs();
    return (safe_ret == ERR_OK) ? error_code : safe_ret;
}

static int check_encoder_freshness(uint32_t now_ms)
{
    uint8_t axis;
    bool waiting = false;
    bool stale_found = false;

    for (axis = 0U; axis < MOTOR_SPEED_AXIS_COUNT; axis++) {
        MotorSpeed_AxisStatus_t *status = &G_motor_status.axis[axis];
        uint32_t reference_ms = status->encoder_seen ?
            G_motor_context[axis].last_encoder_ms : G_motor_initialized_ms;
        uint32_t timeout_ms = status->encoder_seen ?
            MOTOR_SPEED_ENCODER_TIMEOUT_MS :
            MOTOR_SPEED_ENCODER_STARTUP_GRACE_MS;
        bool stale = ((now_ms - reference_ms) > timeout_ms);

        if ((!status->encoder_seen) && (!stale)) waiting = true;
        if (stale && (!status->encoder_stale)) {
            (void)publish_motor_event(EVENT_DRIVE_MOTOR_STALE,
                (MotorSpeed_Axis_t)axis, MOTOR_SPEED_EVENT_ENCODER_STALE);
        }
        status->encoder_stale = stale;
        if (stale) stale_found = true;
    }
    if (stale_found) return ERR_COMM_LOST;
    return waiting ? ERR_BUSY : ERR_OK;
}

static int apply_outputs(void)
{
    int ret = BSP_Tb6612_SetOutput(BSP_TB6612_CHANNEL_LEFT,
        G_motor_status.axis[MOTOR_SPEED_AXIS_LEFT].output_permyriad);

    if (ret != ERR_OK) {
        (void)publish_motor_event(EVENT_DRIVE_MOTOR_FAULT,
            MOTOR_SPEED_AXIS_LEFT, MOTOR_SPEED_EVENT_OUTPUT_FAULT);
        return fail_with_safe_outputs(ret);
    }
    ret = BSP_Tb6612_SetOutput(BSP_TB6612_CHANNEL_RIGHT,
        G_motor_status.axis[MOTOR_SPEED_AXIS_RIGHT].output_permyriad);
    if (ret != ERR_OK) {
        (void)publish_motor_event(EVENT_DRIVE_MOTOR_FAULT,
            MOTOR_SPEED_AXIS_RIGHT, MOTOR_SPEED_EVENT_OUTPUT_FAULT);
        return fail_with_safe_outputs(ret);
    }
    ret = BSP_Tb6612_SetStandby(true);
    if (ret != ERR_OK) {
        (void)publish_motor_event(EVENT_DRIVE_MOTOR_FAULT,
            MOTOR_SPEED_AXIS_COUNT, MOTOR_SPEED_EVENT_OUTPUT_FAULT);
        return fail_with_safe_outputs(ret);
    }
    return ERR_OK;
}

int MotorSpeed_Init(void)
{
    uint32_t now_ms;
    uint8_t axis;
    int ret;

    if (G_motor_status.initialized) return ERR_BUSY;
    ret = BSP_Tb6612_Init();
    if (ret != ERR_OK) return ret;
    ret = Event_Subscribe(EVENT_ENCODER_LEFT_UPDATE, handle_left_encoder);
    if (ret == ERR_OK) {
        ret = Event_Subscribe(EVENT_ENCODER_RIGHT_UPDATE,
                              handle_right_encoder);
    }
    if (ret == ERR_OK) ret = SysTime_GetMs(&now_ms);
    if (ret != ERR_OK) {
        (void)BSP_Tb6612_DeInit();
        return ret;
    }
    G_motor_status = (MotorSpeed_Status_t){0};
    for (axis = 0U; axis < MOTOR_SPEED_AXIS_COUNT; axis++) {
        G_motor_context[axis] = (MotorSpeed_AxisContext_t){0};
        G_motor_context[axis].last_encoder_ms = now_ms;
    }
    G_motor_initialized_ms = now_ms;
    G_motor_status.last_command_ms = now_ms;
    G_motor_status.last_control_ms = now_ms;
    G_motor_status.initialized = true;
    return ERR_OK;
}

int MotorSpeed_DeInit(void)
{
    int safe_ret;
    int bsp_ret;

    if (!G_motor_status.initialized) return ERR_NOT_INIT;
    safe_ret = force_safe_outputs();
    bsp_ret = BSP_Tb6612_DeInit();
    G_motor_status.initialized = false;
    if (safe_ret != ERR_OK) return safe_ret;
    return bsp_ret;
}

int MotorSpeed_SelfTest(void)
{
    BSP_Tb6612_Status_t bsp_status;
    int ret;

    if (!G_motor_status.initialized) return ERR_NOT_INIT;
    ret = BSP_Tb6612_SelfTest();
    if (ret != ERR_OK) return ret;
    ret = BSP_Tb6612_GetStatus(&bsp_status);
    if (ret != ERR_OK) return ret;
    if (!bsp_status.initialized) return ERR_FAULT;
    if ((!G_motor_status.outputs_enabled) &&
        (bsp_status.standby_enabled ||
         (bsp_status.duty_permyriad[BSP_TB6612_CHANNEL_LEFT] != 0) ||
         (bsp_status.duty_permyriad[BSP_TB6612_CHANNEL_RIGHT] != 0))) {
        return ERR_FAULT;
    }
    return ERR_OK;
}

int MotorSpeed_SetTargets(int32_t left_target_cps,
                          int32_t right_target_cps)
{
    uint32_t now_ms;
    uint8_t axis;
    int ret;

    if ((left_target_cps < -MOTOR_SPEED_TARGET_MAX_COUNTS_PER_S) ||
        (left_target_cps > MOTOR_SPEED_TARGET_MAX_COUNTS_PER_S) ||
        (right_target_cps < -MOTOR_SPEED_TARGET_MAX_COUNTS_PER_S) ||
        (right_target_cps > MOTOR_SPEED_TARGET_MAX_COUNTS_PER_S)) {
        return ERR_RANGE;
    }
    if (!G_motor_status.initialized) return ERR_NOT_INIT;
    ret = SysTime_GetMs(&now_ms);
    if (ret != ERR_OK) return ret;
    if (!G_motor_status.outputs_enabled) {
        for (axis = 0U; axis < MOTOR_SPEED_AXIS_COUNT; axis++) {
            G_motor_status.axis[axis].ramped_target_cps = 0;
            G_motor_status.axis[axis].integral_permyriad = 0;
            G_motor_status.axis[axis].output_permyriad = 0;
        }
    }
    G_motor_status.axis[MOTOR_SPEED_AXIS_LEFT].requested_target_cps =
        left_target_cps;
    G_motor_status.axis[MOTOR_SPEED_AXIS_RIGHT].requested_target_cps =
        right_target_cps;
    G_motor_status.last_command_ms = now_ms;
    G_motor_status.command_stale = false;
    G_motor_status.outputs_enabled = true;
    return ERR_OK;
}

int MotorSpeed_Stop(void)
{
    uint32_t now_ms;
    int ret;

    if (!G_motor_status.initialized) return ERR_NOT_INIT;
    ret = force_safe_outputs();
    if (ret != ERR_OK) return ret;
    ret = SysTime_GetMs(&now_ms);
    if (ret != ERR_OK) return ret;
    G_motor_status.last_command_ms = now_ms;
    G_motor_status.command_stale = false;
    return ERR_OK;
}

int MotorSpeed_Service(void)
{
    uint32_t now_ms;
    uint32_t elapsed_ms;
    uint32_t control_elapsed_ms;
    uint8_t axis;
    int ret;

    if (!G_motor_status.initialized) return ERR_NOT_INIT;
    ret = SysTime_GetMs(&now_ms);
    if (ret != ERR_OK) return ret;
    elapsed_ms = now_ms - G_motor_status.last_control_ms;
    if (elapsed_ms < MOTOR_SPEED_CONTROL_PERIOD_MS) return ERR_OK;
    G_motor_status.last_control_ms = now_ms;
    for (axis = 0U; axis < MOTOR_SPEED_AXIS_COUNT; axis++) {
        ret = update_measurement((MotorSpeed_Axis_t)axis, elapsed_ms);
        if (ret != ERR_OK) return ret;
    }
    ret = check_encoder_freshness(now_ms);
    if (ret == ERR_BUSY) return ERR_OK;
    if (ret != ERR_OK) return fail_with_safe_outputs(ret);
    if (!G_motor_status.outputs_enabled) return ERR_OK;
    if ((now_ms - G_motor_status.last_command_ms) >
        MOTOR_SPEED_COMMAND_TIMEOUT_MS) {
        G_motor_status.command_stale = true;
        (void)publish_motor_event(EVENT_DRIVE_MOTOR_STALE,
            MOTOR_SPEED_AXIS_COUNT, MOTOR_SPEED_EVENT_COMMAND_STALE);
        return fail_with_safe_outputs(ERR_COMM_LOST);
    }
    control_elapsed_ms = (elapsed_ms > MOTOR_SPEED_COMMAND_TIMEOUT_MS) ?
        MOTOR_SPEED_COMMAND_TIMEOUT_MS : elapsed_ms;
    for (axis = 0U; axis < MOTOR_SPEED_AXIS_COUNT; axis++) {
        ret = update_ramped_target((MotorSpeed_Axis_t)axis,
                                   control_elapsed_ms);
        if (ret == ERR_OK) {
            ret = calculate_output((MotorSpeed_Axis_t)axis,
                                   control_elapsed_ms);
        }
        if (ret == ERR_OK) ret = apply_reversal_guard((MotorSpeed_Axis_t)axis);
        if (ret != ERR_OK) return ret;
    }
    return apply_outputs();
}

int MotorSpeed_GetStatus(MotorSpeed_Status_t *status)
{
    if (status == NULL) return ERR_PARAM;
    if (!G_motor_status.initialized) return ERR_NOT_INIT;
    *status = G_motor_status;
    return ERR_OK;
}
