/**
 * @file    app_qd_control.h
 * @brief   Application-level QD4310 startup, stop, and recovery interface.
 */

#ifndef APP_QD_CONTROL_H
#define APP_QD_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    APP_QD_CONTROL_STATE_WAIT_READY = 0,
    APP_QD_CONTROL_STATE_ARM_DELAY,
    APP_QD_CONTROL_STATE_ZERO_CURRENT,
    APP_QD_CONTROL_STATE_HOMING,
    APP_QD_CONTROL_STATE_SETTLING,
    APP_QD_CONTROL_STATE_HANDOVER,
    APP_QD_CONTROL_STATE_RUNNING,
    APP_QD_CONTROL_STATE_FAULT
} AppQdControl_State_t;

typedef enum {
    APP_QD_CONTROL_FAULT_NONE = 0,
    APP_QD_CONTROL_FAULT_INITIAL_ANGLE,
    APP_QD_CONTROL_FAULT_ENABLE_TIMEOUT,
    APP_QD_CONTROL_FAULT_WRONG_DIRECTION,
    APP_QD_CONTROL_FAULT_NO_PROGRESS,
    APP_QD_CONTROL_FAULT_HOMING_TIMEOUT,
    APP_QD_CONTROL_FAULT_SETTLE_TIMEOUT,
    APP_QD_CONTROL_FAULT_OVERCURRENT,
    APP_QD_CONTROL_FAULT_COMMAND,
    APP_QD_CONTROL_FAULT_UNEXPECTED_DISARM,
    APP_QD_CONTROL_FAULT_ACTUATOR,
    APP_QD_CONTROL_FAULT_USER_STOP,
    APP_QD_CONTROL_FAULT_ACCEL_TIMEOUT
} AppQdControl_Fault_t;

typedef struct {
    bool available;
    bool restart_pending;
    AppQdControl_State_t state;
    AppQdControl_Fault_t fault;
} AppQdControl_Status_t;

/** Read the application startup state independently of raw driver feedback. */
int AppQdControl_GetStatus(AppQdControl_Status_t *status);

/** Safely disarm, clear recoverable motor errors, and restart the startup chain. */
int AppQdControl_RequestRestart(void);

/** Latch a user-requested emergency stop until RequestRestart is called. */
int AppQdControl_RequestStop(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_QD_CONTROL_H */
