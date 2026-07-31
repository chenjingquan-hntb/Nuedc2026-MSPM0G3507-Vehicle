/**
 * @file    bsp_motor.c
 * @brief   TB6612 双路 H 桥电机驱动 BSP 实现
 * @version 1.0
 * @date    2026-07-30
 */

#include "bsp_motor.h"

#include <stdbool.h>

#include "Config/config_errors.h"
#include "ti_msp_dl_config.h"

#define PWM_PERIOD  4000U

static bool G_motor_initialized;

/*
 * MOTOR_PWM uses a down-counting edge-aligned waveform: the output is high
 * from LOAD to the compare match. Therefore a smaller compare value means a
 * larger effective duty cycle.
 */
static uint32_t speed_to_compare(int16_t speed)
{
    int32_t magnitude = (speed >= 0) ? (int32_t)speed : -(int32_t)speed;
    uint32_t duty_count;

    if (magnitude > BSP_MOTOR_MAX_SPEED) {
        magnitude = BSP_MOTOR_MAX_SPEED;
    }

    duty_count = (uint32_t)((magnitude * (int32_t)PWM_PERIOD) /
                            (int32_t)BSP_MOTOR_MAX_SPEED);
    return PWM_PERIOD - duty_count;
}

int BSP_Motor_Init(void)
{
    if (G_motor_initialized) return ERR_BUSY;

    SYSCFG_DL_MOTOR_PWM_init();
    DL_Timer_setCaptureCompareValue(MOTOR_PWM_INST, PWM_PERIOD,
                                     GPIO_MOTOR_PWM_C2_IDX);
    DL_Timer_setCaptureCompareValue(MOTOR_PWM_INST, PWM_PERIOD,
                                     GPIO_MOTOR_PWM_C3_IDX);
    DL_GPIO_clearPins(MOTOR_AIN1_PORT, MOTOR_AIN1_AIN1_PIN);
    DL_GPIO_clearPins(MOTOR_AIN2_PORT, MOTOR_AIN2_AIN2_PIN);
    DL_GPIO_clearPins(MOTOR_BIN1_PORT, MOTOR_BIN1_BIN1_PIN);
    DL_GPIO_clearPins(MOTOR_BIN2_PORT, MOTOR_BIN2_BIN2_PIN);
    DL_GPIO_setPins(MOTOR_STBY_PORT, MOTOR_STBY_STBY_PIN);

    G_motor_initialized = true;
    return ERR_OK;
}

int BSP_Motor_DeInit(void)
{
    if (!G_motor_initialized) return ERR_NOT_INIT;

    DL_Timer_setCaptureCompareValue(MOTOR_PWM_INST, PWM_PERIOD,
                                     GPIO_MOTOR_PWM_C2_IDX);
    DL_Timer_setCaptureCompareValue(MOTOR_PWM_INST, PWM_PERIOD,
                                     GPIO_MOTOR_PWM_C3_IDX);
    DL_GPIO_clearPins(MOTOR_AIN1_PORT, MOTOR_AIN1_AIN1_PIN);
    DL_GPIO_clearPins(MOTOR_AIN2_PORT, MOTOR_AIN2_AIN2_PIN);
    DL_GPIO_clearPins(MOTOR_BIN1_PORT, MOTOR_BIN1_BIN1_PIN);
    DL_GPIO_clearPins(MOTOR_BIN2_PORT, MOTOR_BIN2_BIN2_PIN);
    DL_GPIO_clearPins(MOTOR_STBY_PORT, MOTOR_STBY_STBY_PIN);

    G_motor_initialized = false;
    return ERR_OK;
}

int BSP_Motor_SetSpeed(BSP_Motor_Channel_t channel, int16_t speed)
{
    uint32_t cc_value;
    uint32_t in1_pin, in2_pin;
    GPIO_Regs *in_port;

    if (!G_motor_initialized) return ERR_NOT_INIT;
    if (channel > BSP_MOTOR_B) return ERR_PARAM;

    if (speed > BSP_MOTOR_MAX_SPEED) speed = BSP_MOTOR_MAX_SPEED;
    if (speed < -BSP_MOTOR_MAX_SPEED) speed = -BSP_MOTOR_MAX_SPEED;

    cc_value = speed_to_compare(speed);

    if (channel == BSP_MOTOR_A) {
        in_port = MOTOR_AIN1_PORT;
        in1_pin = MOTOR_AIN1_AIN1_PIN;
        in2_pin = MOTOR_AIN2_AIN2_PIN;
    } else {
        in_port = MOTOR_BIN1_PORT;
        in1_pin = MOTOR_BIN1_BIN1_PIN;
        in2_pin = MOTOR_BIN2_BIN2_PIN;
    }

    if (speed > 0) {
        DL_GPIO_setPins(in_port, in1_pin);
        DL_GPIO_clearPins(in_port, in2_pin);
    } else if (speed < 0) {
        DL_GPIO_clearPins(in_port, in1_pin);
        DL_GPIO_setPins(in_port, in2_pin);
    } else {
        DL_GPIO_clearPins(in_port, in1_pin | in2_pin);
    }

    DL_Timer_setCaptureCompareValue(MOTOR_PWM_INST, cc_value,
        (channel == BSP_MOTOR_A) ? GPIO_MOTOR_PWM_C2_IDX
                                 : GPIO_MOTOR_PWM_C3_IDX);
    return ERR_OK;
}

int BSP_Motor_Brake(BSP_Motor_Channel_t channel)
{
    uint32_t in1_pin, in2_pin;
    GPIO_Regs *in_port;

    if (!G_motor_initialized) return ERR_NOT_INIT;
    if (channel > BSP_MOTOR_B) return ERR_PARAM;

    if (channel == BSP_MOTOR_A) {
        in_port = MOTOR_AIN1_PORT;
        in1_pin = MOTOR_AIN1_AIN1_PIN;
        in2_pin = MOTOR_AIN2_AIN2_PIN;
    } else {
        in_port = MOTOR_BIN1_PORT;
        in1_pin = MOTOR_BIN1_BIN1_PIN;
        in2_pin = MOTOR_BIN2_BIN2_PIN;
    }

    DL_GPIO_setPins(in_port, in1_pin | in2_pin);
    DL_Timer_setCaptureCompareValue(MOTOR_PWM_INST, 0U,
        (channel == BSP_MOTOR_A) ? GPIO_MOTOR_PWM_C2_IDX
                                 : GPIO_MOTOR_PWM_C3_IDX);
    return ERR_OK;
}

int BSP_Motor_Coast(void)
{
    if (!G_motor_initialized) return ERR_NOT_INIT;

    DL_GPIO_clearPins(MOTOR_AIN1_PORT, MOTOR_AIN1_AIN1_PIN);
    DL_GPIO_clearPins(MOTOR_AIN2_PORT, MOTOR_AIN2_AIN2_PIN);
    DL_GPIO_clearPins(MOTOR_BIN1_PORT, MOTOR_BIN1_BIN1_PIN);
    DL_GPIO_clearPins(MOTOR_BIN2_PORT, MOTOR_BIN2_BIN2_PIN);
    DL_Timer_setCaptureCompareValue(MOTOR_PWM_INST, PWM_PERIOD,
                                     GPIO_MOTOR_PWM_C2_IDX);
    DL_Timer_setCaptureCompareValue(MOTOR_PWM_INST, PWM_PERIOD,
                                     GPIO_MOTOR_PWM_C3_IDX);
    return ERR_OK;
}
