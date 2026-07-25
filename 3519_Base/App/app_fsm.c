/**
 * @file    app_fsm.c
 * @brief   Event-driven application safety state machine
 * @version 1.0
 * @date    2026-07-15
 */

#include "app_fsm.h"

#include <stddef.h>
#include <stdint.h>

#include "Config/config_errors.h"
#include "System/sys_event.h"

static App_State_t G_app_state;
static Event_ID_t G_app_pending_event;
static uint32_t G_app_pending_value;
static bool G_app_event_pending;
static bool G_app_fsm_initialized;

static int get_event_priority(Event_ID_t id)
{
    if (id == EVENT_EMERGENCY_STOP) return 0;
    if ((id == EVENT_HEALTH_STALE) || (id == EVENT_STRATEGY_FAULT) ||
        (id == EVENT_SELF_TEST_FAILED)) return 1;
    if (id == EVENT_SENSOR_FAULT) return 2;
    if (id == EVENT_RESET_REQUEST) return 3;
    if (id == EVENT_STOP_REQUEST) return 4;
    if ((id == EVENT_COMM_LOST) || (id == EVENT_START_REQUEST)) return 5;
    if (id == EVENT_ARM_REQUEST) return 6;
    return 7;
}

static int decode_event_value(const Event_t *event, uint32_t *value)
{
    if ((event == NULL) || (value == NULL)) return ERR_PARAM;
    if (event->payload_length < sizeof(uint32_t)) {
        *value = 0U;
        return ERR_OK;
    }
    *value = (uint32_t)event->payload[0] |
        ((uint32_t)event->payload[1] << 8U) |
        ((uint32_t)event->payload[2] << 16U) |
        ((uint32_t)event->payload[3] << 24U);
    return ERR_OK;
}

static void receive_event(const Event_t *event)
{
    uint32_t value;

    if (event == NULL) return;
    if (decode_event_value(event, &value) != ERR_OK) return;
    if ((!G_app_event_pending) ||
        (get_event_priority(event->id) <
         get_event_priority(G_app_pending_event))) {
        G_app_pending_event = event->id;
        G_app_pending_value = value;
        G_app_event_pending = true;
    }
}

static int subscribe_events(void)
{
    static const Event_ID_t k_events[] = {
        EVENT_SYSTEM_READY, EVENT_SELF_TEST_FAILED, EVENT_SENSOR_FAULT,
        EVENT_COMM_LOST, EVENT_HEALTH_STALE, EVENT_EMERGENCY_STOP,
        EVENT_ARM_REQUEST, EVENT_START_REQUEST, EVENT_STOP_REQUEST,
        EVENT_RESET_REQUEST, EVENT_STRATEGY_FAULT,
    };
    uint8_t index;
    int ret;

    for (index = 0U; index < (uint8_t)(sizeof(k_events) / sizeof(k_events[0]));
         index++) {
        ret = Event_Subscribe(k_events[index], receive_event);
        if (ret != ERR_OK) return ret;
    }
    return ERR_OK;
}

static int select_next_state(Event_ID_t id, uint32_t value,
                             App_State_t *next_state)
{
    if (next_state == NULL) return ERR_PARAM;
    *next_state = G_app_state;
    if (id == EVENT_EMERGENCY_STOP) *next_state = APP_STATE_SAFE_STOP;
    else if (id == EVENT_SELF_TEST_FAILED) *next_state = APP_STATE_FAULT;
    else if ((id == EVENT_HEALTH_STALE) || (id == EVENT_STRATEGY_FAULT)) {
        *next_state = APP_STATE_SAFE_STOP;
    } else if (id == EVENT_SENSOR_FAULT) {
        *next_state = (value != 0U) ? APP_STATE_SAFE_STOP : APP_STATE_DEGRADED;
    } else if ((id == EVENT_COMM_LOST) && (G_app_state == APP_STATE_RUNNING)) {
        *next_state = APP_STATE_DEGRADED;
    } else if ((id == EVENT_SYSTEM_READY) &&
               (G_app_state == APP_STATE_SELF_TEST)) {
        *next_state = APP_STATE_STANDBY;
    } else if ((id == EVENT_ARM_REQUEST) &&
               (G_app_state == APP_STATE_STANDBY)) {
        *next_state = APP_STATE_ARMED;
    } else if ((id == EVENT_START_REQUEST) &&
               (G_app_state == APP_STATE_ARMED)) {
        *next_state = APP_STATE_RUNNING;
    } else if ((id == EVENT_STOP_REQUEST) &&
               ((G_app_state == APP_STATE_RUNNING) ||
                (G_app_state == APP_STATE_DEGRADED) ||
                (G_app_state == APP_STATE_ARMED))) {
        *next_state = APP_STATE_SAFE_STOP;
    } else if ((id == EVENT_RESET_REQUEST) &&
               ((G_app_state == APP_STATE_FAULT) ||
                (G_app_state == APP_STATE_SAFE_STOP))) {
        *next_state = APP_STATE_BOOT;
    }
    return ERR_OK;
}

static int transition_to(App_State_t next_state)
{
    if (next_state >= APP_STATE_COUNT) return ERR_RANGE;
    if (next_state == G_app_state) return ERR_OK;
    G_app_state = next_state;
    return Event_PublishValue(EVENT_APP_STATE_CHANGED, (uint32_t)next_state);
}

int AppFsm_Init(void)
{
    int ret;

    G_app_state = APP_STATE_BOOT;
    G_app_pending_event = EVENT_SYSTEM_READY;
    G_app_pending_value = 0U;
    G_app_event_pending = false;
    ret = subscribe_events();
    if (ret != ERR_OK) return ret;
    G_app_fsm_initialized = true;
    return ERR_OK;
}

int AppFsm_DeInit(void)
{
    if (!G_app_fsm_initialized) return ERR_NOT_INIT;
    G_app_state = APP_STATE_SAFE_STOP;
    G_app_event_pending = false;
    G_app_fsm_initialized = false;
    return ERR_OK;
}

int AppFsm_SelfTest(void)
{
    if (!G_app_fsm_initialized) return ERR_NOT_INIT;
    if (G_app_state >= APP_STATE_COUNT) return ERR_FAULT;
    return ERR_OK;
}

int AppFsm_Service(void)
{
    App_State_t next_state;
    int ret;

    if (!G_app_fsm_initialized) return ERR_NOT_INIT;
    if (G_app_state == APP_STATE_BOOT) {
        return transition_to(APP_STATE_SELF_TEST);
    }
    if (!G_app_event_pending) return ERR_OK;
    ret = select_next_state(G_app_pending_event, G_app_pending_value,
                            &next_state);
    G_app_event_pending = false;
    if (ret != ERR_OK) return ret;
    return transition_to(next_state);
}

int AppFsm_GetState(App_State_t *state)
{
    if (state == NULL) return ERR_PARAM;
    if (!G_app_fsm_initialized) return ERR_NOT_INIT;
    *state = G_app_state;
    return ERR_OK;
}

int AppFsm_IsOperational(bool *operational)
{
    if (operational == NULL) return ERR_PARAM;
    if (!G_app_fsm_initialized) return ERR_NOT_INIT;
    *operational = ((G_app_state == APP_STATE_RUNNING) ||
                    (G_app_state == APP_STATE_DEGRADED));
    return ERR_OK;
}
