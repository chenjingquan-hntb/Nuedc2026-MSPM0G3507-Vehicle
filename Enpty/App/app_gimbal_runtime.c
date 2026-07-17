/**
 * @file    app_gimbal_runtime.c
 * @brief   Gimbal startup and cooperative runtime integration
 * @version 1.0
 * @date    2026-07-17
 */
#include "Config/config_params.h"
#if (APP_ACTIVE_PROFILE == APP_PROFILE_GIMBAL)
#include "app_gimbal_runtime.h"
#include "app_gimbal_runtime_services.h"
#include "app_gimbal_vision.h"
#include <stddef.h>
#include "App/app_health.h"
#include "App/app_scheduler.h"
#include "BSP/bsp_can.h"
#include "BSP/bsp_uart.h"
#include "Config/config_errors.h"
#include "Module/attitude.h"
#include "Module/imu.h"
#include "Module/oled.h"
#include "Module/qd4310_motor.h"
#include "Module/vision_comm.h"
#include "System/sys_debug.h"
#include "System/sys_event.h"
#include "System/sys_time.h"
#define APP_GIMBAL_EVENT_BUDGET_US          60U
#define APP_GIMBAL_HEALTH_BUDGET_US         80U
#define APP_GIMBAL_STARTUP_BUDGET_US        80U
#define APP_GIMBAL_UART_BUDGET_US           30U
#define APP_GIMBAL_IMU_SERVICE_BUDGET_US    80U
#define APP_GIMBAL_IMU_BUDGET_US           650U
#define APP_GIMBAL_IMU_TEMP_BUDGET_US      150U
#define APP_GIMBAL_OLED_SERVICE_BUDGET_US   60U
#define APP_GIMBAL_CAN_BUDGET_US           250U
#define APP_GIMBAL_QD4310_BUDGET_US        250U
#define APP_GIMBAL_VISION_BUDGET_US        120U
#define APP_GIMBAL_IMU_WINDOW_BUDGET_US \
    (APP_GIMBAL_EVENT_BUDGET_US + APP_GIMBAL_IMU_BUDGET_US + \
     APP_GIMBAL_IMU_SERVICE_BUDGET_US)
#if (APP_GIMBAL_IMU_WINDOW_BUDGET_US > APP_SCHEDULER_WINDOW_BUDGET_US)
#error "Gimbal non-deferred IMU window exceeds scheduler budget"
#endif
static AppGimbal_RuntimeStatus_t G_gimbal_runtime_status;
static AppGimbal_Snapshot_t G_gimbal_runtime_snapshot;
static Imu_Vec3_t G_gimbal_runtime_accel;
static Imu_Vec3_t G_gimbal_runtime_gyro;
static float G_gimbal_runtime_temperature_c;
static bool G_gimbal_runtime_emergency_published;
static uint32_t G_gimbal_runtime_motor_command_ms;
static int record_first_error(int result, int *first_error)
{
    if (first_error == NULL) return ERR_PARAM;
    if ((result != ERR_OK) && (result != ERR_NOT_INIT) &&
        (*first_error == ERR_OK)) {
        *first_error = result;
    }
    return ERR_OK;
}
static int set_state(AppGimbal_State_t state)
{
    if (state >= APP_GIMBAL_STATE_COUNT) return ERR_RANGE;
    if (G_gimbal_runtime_status.state == state) return ERR_OK;
    G_gimbal_runtime_status.state = state;
    return Event_PublishValue(EVENT_GIMBAL_STATE_CHANGED, (uint32_t)state);
}
static int enter_safe_stop(bool fault_latched, uint32_t reason)
{
    bool target_fault_latched =
        fault_latched || G_gimbal_runtime_status.fault_latched;
    bool entering_safe_state =
        (G_gimbal_runtime_status.state < APP_GIMBAL_STATE_SAFE_STOP) ||
        (target_fault_latched &&
         (G_gimbal_runtime_status.state != APP_GIMBAL_STATE_FAULT));
    int first_error = ERR_OK;
    int ret;
    G_gimbal_runtime_status.safe_stop_requested = true;
    G_gimbal_runtime_status.fault_latched = target_fault_latched;
    ret = Attitude_SetMotionExpected(true);
    (void)record_first_error(ret, &first_error);
    if (entering_safe_state) {
        ret = Qd4310_DisableAll();
        (void)record_first_error(ret, &first_error);
    }
    if (!G_gimbal_runtime_emergency_published) {
        ret = Event_PublishValue(EVENT_EMERGENCY_STOP, reason);
        (void)record_first_error(ret, &first_error);
        if (ret == ERR_OK) G_gimbal_runtime_emergency_published = true;
    }
    ret = set_state(target_fault_latched ? APP_GIMBAL_STATE_FAULT :
                    APP_GIMBAL_STATE_SAFE_STOP);
    (void)record_first_error(ret, &first_error);
    return first_error;
}
static int event_dispatch_task(void)
{
    return Event_Dispatch(EVENT_DISPATCH_LIMIT);
}
static int health_service_task(void)
{
    AppHealth_Status_t status;
    uint32_t reason = APP_HEALTH_COMPONENT_COUNT;
    uint8_t component;
    int ret = AppHealth_Service();
    if (ret != ERR_OK) return ret;
    ret = AppHealth_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    G_gimbal_runtime_status.healthy =
        status.healthy && G_gimbal_runtime_status.can_ready;
    if (!G_gimbal_runtime_status.healthy &&
        (G_gimbal_runtime_status.state >= APP_GIMBAL_STATE_STANDBY) &&
        (G_gimbal_runtime_status.state < APP_GIMBAL_STATE_SAFE_STOP)) {
        for (component = 0U; component < APP_HEALTH_COMPONENT_COUNT;
             component++) {
            if (status.stale[component]) {
                reason = component;
                break;
            }
        }
        if (!G_gimbal_runtime_status.can_ready) {
            reason = APP_HEALTH_COMPONENT_CAN;
        }
        return enter_safe_stop(false, reason);
    }
    return ERR_OK;
}
static int uart_service_task(void)
{
    int ret = BSP_UART_Service();
    if (ret != ERR_OK) return ret;
    return AppHealth_Heartbeat(APP_HEALTH_COMPONENT_UART);
}
static int vision_service_task(void)
{
    return AppGimbalVision_Service(&G_gimbal_runtime_snapshot,
                                   &G_gimbal_runtime_status.vision_ready);
}
static int imu_service_task(void)
{
    int ret = Imu_Service();
    if ((ret != ERR_OK) && (ret != ERR_BUSY)) return ret;
    return ERR_OK;
}
static int update_attitude(void)
{
    const float k_seconds_per_ms = 0.001f;
    Attitude_Sample_t sample;
    sample.accel_mg.x = G_gimbal_runtime_accel.x;
    sample.accel_mg.y = G_gimbal_runtime_accel.y;
    sample.accel_mg.z = G_gimbal_runtime_accel.z;
    sample.gyro_dps.x = G_gimbal_runtime_gyro.x;
    sample.gyro_dps.y = G_gimbal_runtime_gyro.y;
    sample.gyro_dps.z = G_gimbal_runtime_gyro.z;
    sample.temperature_c = G_gimbal_runtime_temperature_c;
    sample.dt_s = (float)ATTITUDE_UPDATE_PERIOD_MS * k_seconds_per_ms;
    return Attitude_Update(&sample);
}
static int update_gimbal_snapshot(uint32_t sequence)
{
    Attitude_Status_t status;
    uint32_t now_ms;
    int ret = Attitude_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    G_gimbal_runtime_status.imu_ready = status.ready;
    G_gimbal_runtime_snapshot.attitude_ready = status.ready;
    G_gimbal_runtime_snapshot.imu_sequence = sequence;
    if (status.ready) {
        ret = Attitude_GetEuler(&G_gimbal_runtime_snapshot.attitude_deg);
        if (ret != ERR_OK) return ret;
        ret = Attitude_GetAngularRate(
            &G_gimbal_runtime_snapshot.angular_rate_dps);
        if (ret != ERR_OK) return ret;
    }
    ret = SysTime_GetMs(&now_ms);
    if (ret != ERR_OK) return ret;
    G_gimbal_runtime_snapshot.timestamp_ms = now_ms;
    return ERR_OK;
}
static int imu_read_task(void)
{
    Imu_Sample_t sample;
    int ret = Imu_GetSample(&sample);
    if (ret == ERR_BUSY) return ERR_OK;
    if (ret != ERR_OK) return ret;
    if (sample.sequence == G_gimbal_runtime_snapshot.imu_sequence) {
        return ERR_OK;
    }
    G_gimbal_runtime_accel = sample.accel_mg;
    G_gimbal_runtime_gyro = sample.gyro_dps;
    if (!sample.temperature_valid) {
        return AppHealth_Heartbeat(APP_HEALTH_COMPONENT_IMU);
    }
    G_gimbal_runtime_temperature_c = sample.temperature_c;
    ret = update_attitude();
    if (ret != ERR_OK) return ret;
    ret = update_gimbal_snapshot(sample.sequence);
    if (ret != ERR_OK) return ret;
    return AppHealth_Heartbeat(APP_HEALTH_COMPONENT_IMU);
}
static int imu_temperature_task(void)
{
    int ret = Imu_RequestTemperature();
    return (ret == ERR_BUSY) ? ERR_OK : ret;
}
static int degrade_oled(int error_code)
{
    if (error_code == ERR_OK) return ERR_PARAM;
    G_gimbal_runtime_status.oled_degraded = true;
    return ERR_OK;
}
static int oled_service_task(void)
{
    int ret;
    if (G_gimbal_runtime_status.oled_degraded) return ERR_OK;
    ret = Oled_Service();
    return (ret == ERR_OK) ? ERR_OK : degrade_oled(ret);
}
static int can_service_task(void)
{
    BSP_CAN_Status_t status;
    int ret = BSP_CAN_Service();
    if ((ret != ERR_OK) && (ret != ERR_BUSY)) return ret;
    ret = BSP_CAN_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    G_gimbal_runtime_status.can_ready =
        status.initialized && !status.bus_off && !status.recovering &&
        !status.error_passive;
    if (status.bus_off || status.recovering) return ERR_COMM_LOST;
    if (!G_gimbal_runtime_status.can_ready) return ERR_OK;
    return AppHealth_Heartbeat(APP_HEALTH_COMPONENT_CAN);
}
static int update_motor_health(const Qd4310_Status_t *status)
{
    int ret;
    if (status == NULL) return ERR_PARAM;
    G_gimbal_runtime_snapshot.yaw_motor_online =
        status->axis[QD4310_AXIS_YAW].online &&
        !status->axis[QD4310_AXIS_YAW].stale &&
        !status->axis[QD4310_AXIS_YAW].fault_latched;
    G_gimbal_runtime_snapshot.pitch_motor_online =
        status->axis[QD4310_AXIS_PITCH].online &&
        !status->axis[QD4310_AXIS_PITCH].stale &&
        !status->axis[QD4310_AXIS_PITCH].fault_latched;
    if (G_gimbal_runtime_snapshot.yaw_motor_online) {
        ret = AppHealth_Heartbeat(APP_HEALTH_COMPONENT_YAW_MOTOR);
        if (ret != ERR_OK) return ret;
    }
    if (G_gimbal_runtime_snapshot.pitch_motor_online) {
        ret = AppHealth_Heartbeat(APP_HEALTH_COMPONENT_PITCH_MOTOR);
        if (ret != ERR_OK) return ret;
    }
    return ERR_OK;
}
static int send_periodic_motor_disable(void)
{
    uint32_t now_ms;
    int ret = SysTime_GetMs(&now_ms);
    if (ret != ERR_OK) return ret;
    if ((now_ms - G_gimbal_runtime_motor_command_ms) <
        QD4310_COMMAND_PERIOD_MS) return ERR_OK;
    G_gimbal_runtime_motor_command_ms = now_ms;
    return Qd4310_DisableAll();
}
static int qd4310_service_task(void)
{
    Qd4310_Status_t status;
    int service_ret = Qd4310_Service();
    int ret = Qd4310_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    ret = update_motor_health(&status);
    if (ret != ERR_OK) return ret;
    if (status.bus_off || status.recovering) {
        ret = enter_safe_stop(false, APP_HEALTH_COMPONENT_CAN);
    } else if (status.axis[QD4310_AXIS_YAW].fault_latched ||
               status.axis[QD4310_AXIS_PITCH].fault_latched) {
        ret = enter_safe_stop(true, EVENT_GIMBAL_MOTOR_FAULT);
    } else if (status.axis[QD4310_AXIS_YAW].stale ||
               status.axis[QD4310_AXIS_PITCH].stale) {
        ret = enter_safe_stop(false, EVENT_GIMBAL_MOTOR_STALE);
    } else if ((G_gimbal_runtime_status.state <= APP_GIMBAL_STATE_STANDBY) &&
               (status.axis[QD4310_AXIS_YAW].enabled ||
                status.axis[QD4310_AXIS_PITCH].enabled)) {
        ret = enter_safe_stop(true, EVENT_GIMBAL_MOTOR_FAULT);
    }
    if ((ret != ERR_OK) && (ret != ERR_BUSY) &&
        (ret != ERR_COMM_LOST)) return ret;
    if (G_gimbal_runtime_status.state >= APP_GIMBAL_STATE_SAFE_STOP) {
        return send_periodic_motor_disable();
    }
    if ((service_ret != ERR_OK) && (service_ret != ERR_BUSY)) {
        return service_ret;
    }
    return send_periodic_motor_disable();
}
static int startup_service_task(void)
{
    Attitude_Status_t status;
    int ret;
    if (G_gimbal_runtime_status.state == APP_GIMBAL_STATE_SELF_TEST) {
        ret = Imu_SelfTest();
        if (ret == ERR_BUSY) return ERR_OK;
        if (ret != ERR_OK) return ret;
        ret = Attitude_SelfTest();
        if (ret != ERR_OK) return ret;
        ret = BSP_CAN_SelfTest();
        if (ret != ERR_OK) return ret;
        ret = Qd4310_SelfTest();
        if (ret == ERR_BUSY) return ERR_OK;
        if (ret != ERR_OK) return ret;
        ret = VisionComm_SelfTest();
        if (ret == ERR_BUSY) return ERR_OK;
        if (ret != ERR_OK) return ret;
        return set_state(APP_GIMBAL_STATE_IMU_CALIBRATING);
    }
    if (G_gimbal_runtime_status.state !=
        APP_GIMBAL_STATE_IMU_CALIBRATING) return ERR_OK;
    ret = Attitude_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    if (!status.ready || !G_gimbal_runtime_status.can_ready ||
        !G_gimbal_runtime_status.healthy ||
        !G_gimbal_runtime_snapshot.yaw_motor_online ||
        !G_gimbal_runtime_snapshot.pitch_motor_online) return ERR_OK;
    return set_state(APP_GIMBAL_STATE_STANDBY);
}
static const AppTask_Config_t k_gimbal_runtime_tasks[] = {
    {"Event", event_dispatch_task, 1U, 0U, APP_GIMBAL_EVENT_BUDGET_US,
     APP_TASK_CRITICALITY_HARD, APP_TASK_FAILURE_LATCH_FAULT},
    {"CAN", can_service_task, CAN_SERVICE_PERIOD_MS, 0U, APP_GIMBAL_CAN_BUDGET_US,
     APP_TASK_CRITICALITY_SERVICE, APP_TASK_FAILURE_SAFE_STOP},
    {"QD4310", qd4310_service_task, QD4310_SERVICE_PERIOD_MS, 0U,
     APP_GIMBAL_QD4310_BUDGET_US, APP_TASK_CRITICALITY_SERVICE,
     APP_TASK_FAILURE_SAFE_STOP},
    {"Startup", startup_service_task, 5U, 1U, APP_GIMBAL_STARTUP_BUDGET_US,
     APP_TASK_CRITICALITY_SERVICE, APP_TASK_FAILURE_LATCH_FAULT},
    {"Health", health_service_task, APP_HEALTH_SERVICE_PERIOD_MS, 4U,
     APP_GIMBAL_HEALTH_BUDGET_US, APP_TASK_CRITICALITY_HARD,
     APP_TASK_FAILURE_LATCH_FAULT},
    {"UART", uart_service_task, 1U, 0U, APP_GIMBAL_UART_BUDGET_US,
     APP_TASK_CRITICALITY_SERVICE, APP_TASK_FAILURE_DEGRADE},
    {"Vision", vision_service_task, VISION_COMM_SERVICE_PERIOD_MS, 0U,
     APP_GIMBAL_VISION_BUDGET_US, APP_TASK_CRITICALITY_SERVICE,
     APP_TASK_FAILURE_SAFE_STOP},
    {"IMU_Service", imu_service_task, 1U, 0U, APP_GIMBAL_IMU_SERVICE_BUDGET_US,
     APP_TASK_CRITICALITY_CONTROL_COMM, APP_TASK_FAILURE_SAFE_STOP},
    {"IMU", imu_read_task, ATTITUDE_UPDATE_PERIOD_MS, 1U,
     APP_GIMBAL_IMU_BUDGET_US, APP_TASK_CRITICALITY_CONTROL,
     APP_TASK_FAILURE_SAFE_STOP},
    {"IMU_Temp", imu_temperature_task, ATTITUDE_TEMPERATURE_PERIOD_MS, 500U,
     APP_GIMBAL_IMU_TEMP_BUDGET_US, APP_TASK_CRITICALITY_SERVICE,
     APP_TASK_FAILURE_CONTINUE},
    {"OLED_Service", oled_service_task, OLED_SERVICE_PERIOD_MS, 0U,
     APP_GIMBAL_OLED_SERVICE_BUDGET_US, APP_TASK_CRITICALITY_SERVICE,
     APP_TASK_FAILURE_DEGRADE},
};
static int initialize_scheduler(void)
{
    const uint8_t k_task_count = (uint8_t)(sizeof(k_gimbal_runtime_tasks) /
                                           sizeof(k_gimbal_runtime_tasks[0]));
    uint8_t index;
    int ret = AppScheduler_Init();
    if (ret != ERR_OK) return ret;
    for (index = 0U; index < k_task_count; index++) {
        ret = AppScheduler_Register(&k_gimbal_runtime_tasks[index]);
        if (ret != ERR_OK) return ret;
    }
    G_gimbal_runtime_status.registered_task_count = k_task_count;
    G_gimbal_runtime_status.reserved_task_slots =
        APP_SCHEDULER_MAX_TASKS - k_task_count;
    return ERR_OK;
}
int AppGimbalRuntime_Init(void)
{
    bool startup_safe_stop;
    int ret;
    if (G_gimbal_runtime_status.initialized) return ERR_BUSY;
    G_gimbal_runtime_status = (AppGimbal_RuntimeStatus_t){0};
    G_gimbal_runtime_snapshot = (AppGimbal_Snapshot_t){0};
    G_gimbal_runtime_status.state = APP_GIMBAL_STATE_BOOT;
    G_gimbal_runtime_status.active_profile = (uint8_t)APP_ACTIVE_PROFILE;
    G_gimbal_runtime_emergency_published = false;
    G_gimbal_runtime_motor_command_ms = 0U;
    ret = initialize_scheduler();
    if (ret == ERR_OK) ret = AppGimbalRuntimeServices_Init(
        &G_gimbal_runtime_status.oled_degraded, &startup_safe_stop);
    if (ret != ERR_OK) {
        (void)AppGimbalRuntimeServices_DeInit();
        G_gimbal_runtime_status = (AppGimbal_RuntimeStatus_t){0};
        G_gimbal_runtime_snapshot = (AppGimbal_Snapshot_t){0};
        return ret;
    }
    G_gimbal_runtime_status.initialized = true;
    ret = startup_safe_stop ? enter_safe_stop(false,
        APP_HEALTH_COMPONENT_CAN) : set_state(APP_GIMBAL_STATE_SELF_TEST);
    if (ret != ERR_OK) (void)enter_safe_stop(true, (uint32_t)ret);
    (void)Debug_Log(LOG_INFO, "GIMBAL", "Runtime framework started");
    return ERR_OK;
}
int AppGimbalRuntime_DeInit(void)
{
    bool disabled_confirmed;
    bool was_safe_state;
    int first_error = ERR_OK;
    int ret;
    if (!G_gimbal_runtime_status.initialized) return ERR_NOT_INIT;
    was_safe_state =
        G_gimbal_runtime_status.state >= APP_GIMBAL_STATE_SAFE_STOP;
    ret = enter_safe_stop(false, 0U);
    (void)record_first_error(ret, &first_error);
    ret = BSP_CAN_Service();
    (void)record_first_error(ret, &first_error);
    ret = Qd4310_Service();
    (void)record_first_error(ret, &first_error);
    ret = Qd4310_AreAxesDisabled(&disabled_confirmed);
    (void)record_first_error(ret, &first_error);
    if ((ret != ERR_OK) || !disabled_confirmed) {
        if ((ret == ERR_OK) && was_safe_state) {
            ret = Qd4310_DisableAll();
            (void)record_first_error(ret, &first_error);
            ret = BSP_CAN_Service();
            (void)record_first_error(ret, &first_error);
        }
        return (first_error == ERR_OK) ? ERR_BUSY : first_error;
    }
    if ((first_error == ERR_BUSY) || (first_error == ERR_COMM_LOST)) first_error = ERR_OK;
    ret = AppGimbalRuntimeServices_DeInit();
    (void)record_first_error(ret, &first_error);
    G_gimbal_runtime_status.initialized = false;
    return first_error;
}
int AppGimbalRuntime_SelfTest(void)
{
    AppScheduler_Stats_t scheduler_status;
    int ret;
    if (!G_gimbal_runtime_status.initialized) return ERR_NOT_INIT;
    if (G_gimbal_runtime_status.active_profile != APP_PROFILE_GIMBAL) {
        return ERR_FAULT;
    }
    ret = AppHealth_SelfTest();
    if (ret != ERR_OK) return ret;
    ret = Qd4310_SelfTest();
    if (ret != ERR_OK) return ret;
    ret = VisionComm_SelfTest();
    if (ret != ERR_OK) return ret;
    ret = AppScheduler_GetStats(&scheduler_status);
    if (ret != ERR_OK) return ret;
    if (scheduler_status.task_count !=
        G_gimbal_runtime_status.registered_task_count) return ERR_FAULT;
    return ERR_OK;
}
int AppGimbalRuntime_RunOnce(void)
{
    bool safe_stop;
    bool fault_latched;
    int ret;
    int safety_ret;
    if (!G_gimbal_runtime_status.initialized) return ERR_NOT_INIT;
    ret = AppScheduler_Run();
    safety_ret = AppScheduler_GetSafetyState(&safe_stop, &fault_latched);
    if (safety_ret != ERR_OK) return safety_ret;
    if (safe_stop || fault_latched) {
        (void)enter_safe_stop(fault_latched, fault_latched ? 1U : 0U);
    }
    G_gimbal_runtime_status.safe_stop_requested |= safe_stop;
    G_gimbal_runtime_status.fault_latched |= fault_latched;
    if ((ret != ERR_TIMING) &&
        !G_gimbal_runtime_status.safe_stop_requested &&
        !G_gimbal_runtime_status.fault_latched) {
        (void)AppHealth_Heartbeat(APP_HEALTH_COMPONENT_SCHEDULER);
    }
    return ret;
}
int AppGimbalRuntime_GetStatus(AppGimbal_RuntimeStatus_t *status)
{
    if (status == NULL) return ERR_PARAM;
    if (!G_gimbal_runtime_status.initialized) return ERR_NOT_INIT;
    *status = G_gimbal_runtime_status;
    return ERR_OK;
}
int AppGimbalRuntime_GetSnapshot(AppGimbal_Snapshot_t *snapshot)
{
    if (snapshot == NULL) return ERR_PARAM;
    if (!G_gimbal_runtime_status.initialized) return ERR_NOT_INIT;
    *snapshot = G_gimbal_runtime_snapshot;
    return ERR_OK;
}
#endif
