/**
 * @file    line_follower.c
 * @brief   寰嚎涓茬骇鎺у埗涓庣粓鐐规娴嬫ā鍧楀疄鐜?(澶栫幆浣嶇疆PD + 鍐呯幆閫熷害PID)
 * @version 1.0
 * @date    2026-07-30
 */

#include "line_follower.h"

#include <stdbool.h>
#include <stddef.h>

#include "BSP/bsp_motor.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "Module/line_sensor.h"
#include "Module/menu.h"

static LineFollower_State_t G_state;
static int32_t G_ema_position_0p1_mm;
static int32_t G_last_error_0p1_mm;
static int32_t G_steer_integral;
static int32_t G_prev_steer_cmd;
static uint32_t G_startup_elapsed_ms;
static uint32_t G_speed_ramp_elapsed_ms;
static uint32_t G_finish_hold_ms;
static bool G_initialized;
static bool G_ema_initialized;

int LineFollower_Init(void)
{
    if (G_initialized) return ERR_BUSY;

    G_state = LINE_FOLLOWER_STARTUP;
    G_ema_position_0p1_mm = 0;
    G_last_error_0p1_mm = 0;
    G_steer_integral = 0;
    G_prev_steer_cmd = 0;
    G_startup_elapsed_ms = 0U;
    G_speed_ramp_elapsed_ms = 0U;
    G_finish_hold_ms = 0U;
    G_initialized = true;
    G_ema_initialized = false;
    return ERR_OK;
}

int LineFollower_Service(void)
{
    LineSensor_Data_t data;
    int32_t steer;
    int32_t error;
    int16_t left_speed;
    int16_t right_speed;
    int16_t commanded_base_speed;
    bool speed_ramp_active;
    int32_t ramp_permille;
    int32_t ramp_squared;
    int32_t smooth_permille;
    int ret;

    if (!G_initialized) return ERR_NOT_INIT;
    if ((G_state == LINE_FOLLOWER_STOPPED) ||
        (G_state == LINE_FOLLOWER_FINISHED) ||
        (G_state == LINE_FOLLOWER_LOST)) return ERR_STRATEGY;

    ret = LineSensor_GetData(&data);
    if (ret == ERR_BUSY) return ERR_BUSY;
    if (ret != ERR_OK) {
        (void)LineFollower_Stop();
        G_state = LINE_FOLLOWER_LOST;
        return ret;
    }
    if (data.status == LINE_SENSOR_STATUS_LOST) {
        (void)LineFollower_Stop();
        G_state = LINE_FOLLOWER_LOST;
        return ERR_STRATEGY;
    }
    if ((data.status == LINE_SENSOR_STATUS_CALIBRATION_INVALID) ||
        (data.status == LINE_SENSOR_STATUS_HARDWARE_FAULT)) {
        (void)LineFollower_Stop();
        G_state = LINE_FOLLOWER_LOST;
        return ERR_STRATEGY;
    }

    /* Load runtime-tunable parameters */
    int16_t base_speed       = Menu_GetParam(MENU_PARAM_BASE_SPEED);
    int16_t pos_kp           = Menu_GetParam(MENU_PARAM_POS_KP);
    int16_t pos_kd           = Menu_GetParam(MENU_PARAM_POS_KD);
    int16_t spd_kp           = Menu_GetParam(MENU_PARAM_SPD_KP);
    int16_t spd_kd           = Menu_GetParam(MENU_PARAM_SPD_KD);
    int16_t spd_ki           = Menu_GetParam(MENU_PARAM_SPD_KI);
    int16_t startup_delay_ms = Menu_GetParam(MENU_PARAM_STARTUP_DELAY);
    int16_t finish_active    = Menu_GetParam(MENU_PARAM_FINISH_ACTIVE);
    int16_t finish_hold_ms   = Menu_GetParam(MENU_PARAM_FINISH_HOLD);
    int16_t ema_alpha        = Menu_GetParam(MENU_PARAM_EMA_ALPHA);

    /* Hold both traction motors at zero until the configured delay expires. */
    if (G_state == LINE_FOLLOWER_STARTUP) {
        if (G_startup_elapsed_ms < (uint32_t)startup_delay_ms) {
            G_startup_elapsed_ms += LINE_FOLLOWER_SERVICE_PERIOD_MS;
            if (G_startup_elapsed_ms > (uint32_t)startup_delay_ms) {
                G_startup_elapsed_ms = (uint32_t)startup_delay_ms;
            }
            ret = BSP_Motor_SetSpeed(BSP_MOTOR_A, 0);
            if (ret != ERR_OK) return ret;
            return BSP_Motor_SetSpeed(BSP_MOTOR_B, 0);
        }
        G_state = LINE_FOLLOWER_FOLLOWING;
        G_speed_ramp_elapsed_ms = 0U;
    }

    /* A slow traction ramp lets the stable 5 Hz acceleration path track the
     * startup transient without exposing the rocker to the 10 Hz vibration. */
    speed_ramp_active =
        (G_speed_ramp_elapsed_ms < LINE_FOLLOWER_SPEED_RAMP_MS);
    if (speed_ramp_active) {
        G_speed_ramp_elapsed_ms += LINE_FOLLOWER_SERVICE_PERIOD_MS;
        if (G_speed_ramp_elapsed_ms > LINE_FOLLOWER_SPEED_RAMP_MS) {
            G_speed_ramp_elapsed_ms = LINE_FOLLOWER_SPEED_RAMP_MS;
        }
        ramp_permille =
            ((int32_t)G_speed_ramp_elapsed_ms * 1000) /
            (int32_t)LINE_FOLLOWER_SPEED_RAMP_MS;
        ramp_squared = ramp_permille * ramp_permille;
        /* Cubic smoothstep: 3u^2 - 2u^3. Speed and acceleration start
         * continuously, avoiding the acceleration step of a linear ramp. */
        smooth_permille = ((3 * ramp_squared) / 1000) -
            ((2 * ramp_squared * ramp_permille) / 1000000);
        commanded_base_speed = (int16_t)
            (((int32_t)base_speed * smooth_permille) / 1000);
        speed_ramp_active =
            (G_speed_ramp_elapsed_ms < LINE_FOLLOWER_SPEED_RAMP_MS);
    } else {
        commanded_base_speed = base_speed;
    }

    /* Finish detection starts after the soft-start ramp. */
    if ((G_state == LINE_FOLLOWER_FOLLOWING) && !speed_ramp_active) {
        if (data.active_count >= (uint8_t)finish_active) {
            G_finish_hold_ms += LINE_FOLLOWER_SERVICE_PERIOD_MS;
            if (G_finish_hold_ms >= (uint32_t)finish_hold_ms) {
                (void)BSP_Motor_Brake(BSP_MOTOR_A);
                (void)BSP_Motor_Brake(BSP_MOTOR_B);
                G_state = LINE_FOLLOWER_FINISHED;
                return ERR_OK;
            }
        } else {
            G_finish_hold_ms = 0U;
        }
    }

    /* === Outer loop: position PD controller === */

    /* EMA filter on raw position (low-pass, suppress sensor jitter) */
    if (!G_ema_initialized) {
        G_ema_position_0p1_mm = (int32_t)data.position_0p1_mm;
        G_ema_initialized = true;
    } else {
        int32_t pos = (int32_t)data.position_0p1_mm;
        int32_t diff = pos - G_ema_position_0p1_mm;
        G_ema_position_0p1_mm += ((int32_t)ema_alpha * diff) / 100;
    }

    /* PD: error = filtered position, target = 0 (line center) */
    error = G_ema_position_0p1_mm;
    {
        int32_t derivative;
        int32_t steer_cmd;
        int32_t p_term;
        int32_t i_term;
        int32_t d_term;
        int32_t steer_diff;

        derivative = error - G_last_error_0p1_mm;
        G_last_error_0p1_mm = error;

        steer_cmd = ((int32_t)pos_kp * error +
                      (int32_t)pos_kd * derivative) / 40;

        /* === Inner loop: speed PID controller (gains stored 脳10) === */

        p_term = ((int32_t)spd_kp * steer_cmd) / 1000;

        /* Do not wind up the speed integral while the soft-start ramp
         * intentionally limits available traction and steering authority. */
        if (speed_ramp_active) {
            G_steer_integral = 0;
        } else {
            G_steer_integral += steer_cmd;
            if (G_steer_integral > LINE_FOLLOWER_INTEGRAL_MAX) {
                G_steer_integral = LINE_FOLLOWER_INTEGRAL_MAX;
            }
            if (G_steer_integral < -LINE_FOLLOWER_INTEGRAL_MAX) {
                G_steer_integral = -LINE_FOLLOWER_INTEGRAL_MAX;
            }
        }
        i_term = ((int32_t)spd_ki * G_steer_integral) / 1000;

        /* D term: rate of change of steer command */
        steer_diff = steer_cmd - G_prev_steer_cmd;
        G_prev_steer_cmd = steer_cmd;
        d_term = ((int32_t)spd_kd * steer_diff) / 1000;

        steer = p_term + i_term + d_term;
    }

    /* === Motor output === */

    /* 宸€熼檺骞咃細steer 骞呭害涓嶅緱瓒呰繃褰撳墠 base_speed */
    if (steer > (int32_t)commanded_base_speed) {
        steer = (int32_t)commanded_base_speed;
    }
    if (steer < -(int32_t)commanded_base_speed) {
        steer = -(int32_t)commanded_base_speed;
    }

    /* Differential motor mix: left-side correction increases the left wheel speed. */
    left_speed = (int16_t)((int32_t)commanded_base_speed + steer);
    right_speed = (int16_t)((int32_t)commanded_base_speed - steer);
    ret = BSP_Motor_SetSpeed(BSP_MOTOR_A, left_speed);
    if (ret != ERR_OK) return ret;
    ret = BSP_Motor_SetSpeed(BSP_MOTOR_B, right_speed);
    if (ret != ERR_OK) return ret;

    return ERR_OK;
}

int LineFollower_Stop(void)
{
    if (!G_initialized) return ERR_NOT_INIT;

    (void)BSP_Motor_Brake(BSP_MOTOR_A);
    (void)BSP_Motor_Brake(BSP_MOTOR_B);
    G_state = LINE_FOLLOWER_STOPPED;
    G_initialized = false;
    return ERR_OK;
}

int LineFollower_GetState(LineFollower_State_t *state)
{
    if (state == NULL) return ERR_PARAM;
    *state = G_state;
    return ERR_OK;
}
