/**
 * @file  test_app.c
 * @brief Event, FSM, and health supervision tests
 */

#ifdef INCLUDE_TESTS

#include "test_app.h"

#include <stdbool.h>
#include <stddef.h>

#include "App/app_fsm.h"
#include "App/app_health.h"
#include "Config/config_board.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "System/sys_event.h"
#include "System/sys_tick.h"

static bool G_test_emergency_received;
static bool G_test_comm_lost_received;

static void receive_emergency(const Event_t *event)
{
    if ((event != NULL) && (event->id == EVENT_EMERGENCY_STOP)) {
        G_test_emergency_received = true;
    }
}

static void receive_comm_lost(const Event_t *event)
{
    if ((event != NULL) && (event->id == EVENT_COMM_LOST)) {
        G_test_comm_lost_received = true;
    }
}

static int heartbeat_critical_components(void)
{
    int ret = AppHealth_Heartbeat(APP_HEALTH_COMPONENT_IMU);

    if (ret != ERR_OK) return ret;
    ret = AppHealth_Heartbeat(APP_HEALTH_COMPONENT_SCHEDULER);
    if (ret != ERR_OK) return ret;
#if (APP_ACTIVE_PROFILE == APP_PROFILE_DRIVE_DUAL)
    ret = AppHealth_Heartbeat(APP_HEALTH_COMPONENT_CAN);
    if (ret != ERR_OK) return ret;
    ret = AppHealth_Heartbeat(APP_HEALTH_COMPONENT_LEFT_MOTOR);
    if (ret != ERR_OK) return ret;
    ret = AppHealth_Heartbeat(APP_HEALTH_COMPONENT_RIGHT_MOTOR);
    if (ret != ERR_OK) return ret;
    return AppHealth_Heartbeat(APP_HEALTH_COMPONENT_VISION);
#else
    ret = AppHealth_Heartbeat(APP_HEALTH_COMPONENT_LINE_SENSOR);
    if (ret != ERR_OK) return ret;
#if (TB6612_HARDWARE_CONFIGURED != 0U)
    ret = AppHealth_Heartbeat(APP_HEALTH_COMPONENT_LEFT_MOTOR);
    if (ret != ERR_OK) return ret;
    return AppHealth_Heartbeat(APP_HEALTH_COMPONENT_RIGHT_MOTOR);
#else
    return ERR_OK;
#endif
#endif
}

static int test_safety_latch(void)
{
    uint8_t index;
    int ret = Event_Init();

    if (ret != ERR_OK) return ret;
    ret = Event_Subscribe(EVENT_EMERGENCY_STOP, receive_emergency);
    if (ret != ERR_OK) return ret;
    for (index = 0U; index < EVENT_QUEUE_CAPACITY; index++) {
        ret = Event_PublishValue(EVENT_SENSOR_READY, index);
        if (ret != ERR_OK) return ret;
    }
    if (Event_PublishValue(EVENT_SENSOR_READY, 0U) != ERR_BUSY) {
        return ERR_FAULT;
    }
    G_test_emergency_received = false;
    ret = Event_PublishValue(EVENT_EMERGENCY_STOP, 0U);
    if (ret != ERR_OK) return ret;
    ret = Event_Dispatch(1U);
    if (ret != ERR_OK) return ret;
    return G_test_emergency_received ? ERR_OK : ERR_FAULT;
}

static int publish_and_service(Event_ID_t id)
{
    int ret = Event_PublishValue(id, 0U);

    if (ret != ERR_OK) return ret;
    ret = Event_Dispatch(EVENT_DISPATCH_LIMIT);
    if (ret != ERR_OK) return ret;
    return AppFsm_Service();
}

static int expect_state(App_State_t expected)
{
    App_State_t state;
    int ret = AppFsm_GetState(&state);

    if (ret != ERR_OK) return ret;
    return (state == expected) ? ERR_OK : ERR_FAULT;
}

static int test_fsm_transitions(void)
{
    int ret = Event_Init();

    if (ret != ERR_OK) return ret;
    ret = AppFsm_Init();
    if (ret != ERR_OK) return ret;
    ret = AppFsm_Service();
    if (ret != ERR_OK) return ret;
    ret = publish_and_service(EVENT_SYSTEM_READY);
    if (ret != ERR_OK) return ret;
    ret = expect_state(APP_STATE_STANDBY);
    if (ret != ERR_OK) return ret;
    ret = publish_and_service(EVENT_START_REQUEST);
    if (ret != ERR_OK) return ret;
    ret = expect_state(APP_STATE_STANDBY);
    if (ret != ERR_OK) return ret;
    ret = publish_and_service(EVENT_ARM_REQUEST);
    if (ret != ERR_OK) return ret;
    ret = publish_and_service(EVENT_START_REQUEST);
    if (ret != ERR_OK) return ret;
    ret = expect_state(APP_STATE_RUNNING);
    if (ret != ERR_OK) return ret;
    ret = publish_and_service(EVENT_EMERGENCY_STOP);
    if (ret != ERR_OK) return ret;
    ret = expect_state(APP_STATE_SAFE_STOP);
    if (ret != ERR_OK) return ret;
    ret = publish_and_service(EVENT_RESET_REQUEST);
    if (ret != ERR_OK) return ret;
    ret = AppFsm_Service();
    if (ret != ERR_OK) return ret;
    ret = publish_and_service(EVENT_SYSTEM_READY);
    if (ret != ERR_OK) return ret;
    ret = expect_state(APP_STATE_STANDBY);
    (void)AppFsm_DeInit();
    return ret;
}

static int test_noncritical_stale(void)
{
    AppHealth_Status_t status;
    uint16_t elapsed;
    int ret = Event_Init();

    if (ret != ERR_OK) return ret;
    ret = Event_Subscribe(EVENT_COMM_LOST, receive_comm_lost);
    if (ret != ERR_OK) return ret;
    ret = Event_Subscribe(EVENT_EMERGENCY_STOP, receive_emergency);
    if (ret != ERR_OK) return ret;
    ret = AppHealth_Init();
    if (ret != ERR_OK) return ret;
    for (elapsed = 0U; elapsed <= APP_HEALTH_STARTUP_GRACE_MS; elapsed++) {
        AppTick_IRQHandler();
    }
    ret = heartbeat_critical_components();
    if (ret != ERR_OK) return ret;
    G_test_comm_lost_received = false;
    G_test_emergency_received = false;
    ret = AppHealth_Service();
    if (ret != ERR_OK) return ret;
    ret = Event_Dispatch(EVENT_DISPATCH_LIMIT);
    if (ret != ERR_OK) return ret;
    ret = AppHealth_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    if ((!status.healthy) || (!G_test_comm_lost_received) ||
        G_test_emergency_received) return ERR_FAULT;
    return AppHealth_DeInit();
}

static int test_watchdog_gate(void)
{
    AppHealth_Status_t before;
    AppHealth_Status_t after;
    uint16_t elapsed;
    int ret = Event_Init();

    if (ret != ERR_OK) return ret;
    ret = AppHealth_Init();
    if (ret != ERR_OK) return ret;
    ret = AppHealth_GetStatus(&before);
    if (ret != ERR_OK) return ret;
    for (elapsed = 0U; elapsed <= APP_HEALTH_UART_TIMEOUT_MS; elapsed++) {
        AppTick_IRQHandler();
    }
    ret = AppHealth_Service();
    if (ret != ERR_OK) return ret;
    ret = AppHealth_GetStatus(&after);
    if (ret != ERR_OK) return ret;
    if (after.healthy ||
        (after.watchdog_feed_count != before.watchdog_feed_count)) {
        return ERR_FAULT;
    }
    return AppHealth_DeInit();
}

int Test_App_RunAll(void)
{
    int ret = test_safety_latch();

    if (ret == ERR_OK) ret = test_fsm_transitions();
    if (ret == ERR_OK) ret = test_watchdog_gate();
    if (ret == ERR_OK) ret = test_noncritical_stale();
    return ret;
}

#endif /* INCLUDE_TESTS */
