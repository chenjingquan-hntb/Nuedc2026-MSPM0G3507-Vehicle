/**
 * @file    sys_event.c
 * @brief   Fixed-capacity task queue and ISR mailbox event service
 * @version 1.0
 * @date    2026-07-15
 */

#include "sys_event.h"

#include <stdbool.h>
#include <stddef.h>

#include "Config/config_errors.h"
#include "System/sys_time.h"
#include <ti/devices/msp/msp.h>

typedef struct {
    volatile bool ready;
    volatile uint16_t count;
    volatile uint32_t value;
} Event_Mailbox_t;

static Event_t G_event_queue[EVENT_QUEUE_CAPACITY];
static Event_Callback_t
    G_event_callbacks[EVENT_ID_COUNT][EVENT_MAX_SUBSCRIBERS];
static Event_Mailbox_t G_event_mailboxes[EVENT_ID_COUNT];
static Event_Stats_t G_event_stats;
static uint8_t G_event_head;
static uint8_t G_event_tail;
static volatile bool G_event_safety_latch;
static bool G_event_initialized;

static int increment_published(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    G_event_stats.published++;
    if (primask == 0U) __enable_irq();
    return ERR_OK;
}

static int set_event_value(Event_t *event, Event_ID_t id, uint32_t value)
{
    if (event == NULL) return ERR_PARAM;
    if (id >= EVENT_ID_COUNT) return ERR_RANGE;
    *event = (Event_t){0};
    event->id = id;
    event->payload_length = sizeof(value);
    event->payload[0] = (uint8_t)(value & 0xFFU);
    event->payload[1] = (uint8_t)((value >> 8U) & 0xFFU);
    event->payload[2] = (uint8_t)((value >> 16U) & 0xFFU);
    event->payload[3] = (uint8_t)((value >> 24U) & 0xFFU);
    return ERR_OK;
}

static int dispatch_event(const Event_t *event)
{
    uint8_t subscriber;

    if (event == NULL) return ERR_PARAM;
    for (subscriber = 0U; subscriber < EVENT_MAX_SUBSCRIBERS; subscriber++) {
        Event_Callback_t callback =
            G_event_callbacks[event->id][subscriber];
        if (callback != NULL) callback(event);
    }
    G_event_stats.dispatched++;
    return ERR_OK;
}

static int take_safety_event(Event_t *event, bool *available)
{
    uint32_t primask;

    if ((event == NULL) || (available == NULL)) return ERR_PARAM;
    primask = __get_PRIMASK();
    __disable_irq();
    *available = G_event_safety_latch;
    G_event_safety_latch = false;
    if (primask == 0U) __enable_irq();
    if (!(*available)) return ERR_OK;
    return set_event_value(event, EVENT_EMERGENCY_STOP, 0U);
}

static int take_mailbox_event(Event_t *event, bool *available)
{
    uint32_t primask;
    uint8_t id;

    if ((event == NULL) || (available == NULL)) return ERR_PARAM;
    *available = false;
    for (id = 0U; id < EVENT_ID_COUNT; id++) {
        primask = __get_PRIMASK();
        __disable_irq();
        if (G_event_mailboxes[id].ready) {
            uint32_t value = G_event_mailboxes[id].value;
            G_event_mailboxes[id].ready = false;
            G_event_mailboxes[id].count = 0U;
            if (primask == 0U) __enable_irq();
            *available = true;
            return set_event_value(event, (Event_ID_t)id, value);
        }
        if (primask == 0U) __enable_irq();
    }
    return ERR_OK;
}

static int take_queue_event(Event_t *event, bool *available)
{
    if ((event == NULL) || (available == NULL)) return ERR_PARAM;
    *available = (G_event_stats.queue_count > 0U);
    if (!(*available)) return ERR_OK;
    *event = G_event_queue[G_event_tail];
    G_event_tail = (uint8_t)((G_event_tail + 1U) % EVENT_QUEUE_CAPACITY);
    G_event_stats.queue_count--;
    return ERR_OK;
}

int Event_Init(void)
{
    uint8_t id;
    uint8_t subscriber;

    G_event_head = 0U;
    G_event_tail = 0U;
    G_event_safety_latch = false;
    G_event_stats = (Event_Stats_t){0};
    for (id = 0U; id < EVENT_ID_COUNT; id++) {
        G_event_mailboxes[id] = (Event_Mailbox_t){0};
        for (subscriber = 0U; subscriber < EVENT_MAX_SUBSCRIBERS;
             subscriber++) {
            G_event_callbacks[id][subscriber] = NULL;
        }
    }
    G_event_initialized = true;
    return ERR_OK;
}

int Event_Publish(const Event_t *event)
{
    Event_t copy;
    int ret;

    if (event == NULL) return ERR_PARAM;
    if ((event->id >= EVENT_ID_COUNT) ||
        (event->payload_length > EVENT_PAYLOAD_SIZE)) return ERR_RANGE;
    if (!G_event_initialized) return ERR_NOT_INIT;
    if (event->id == EVENT_EMERGENCY_STOP) {
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        G_event_safety_latch = true;
        G_event_stats.published++;
        if (primask == 0U) __enable_irq();
        return ERR_OK;
    }
    if (G_event_stats.queue_count >= EVENT_QUEUE_CAPACITY) {
        G_event_stats.dropped++;
        return ERR_BUSY;
    }
    copy = *event;
    if (copy.timestamp_ms == 0U) {
        ret = SysTime_GetMs(&copy.timestamp_ms);
        if (ret != ERR_OK) return ret;
    }
    G_event_queue[G_event_head] = copy;
    G_event_head = (uint8_t)((G_event_head + 1U) % EVENT_QUEUE_CAPACITY);
    G_event_stats.queue_count++;
    if (G_event_stats.queue_count > G_event_stats.queue_high_watermark) {
        G_event_stats.queue_high_watermark = G_event_stats.queue_count;
    }
    return increment_published();
}

int Event_PublishValue(Event_ID_t id, uint32_t value)
{
    Event_t event;
    int ret = set_event_value(&event, id, value);

    if (ret != ERR_OK) return ret;
    return Event_Publish(&event);
}

int Event_PublishFromISR(Event_ID_t id, uint32_t value)
{
    Event_Mailbox_t *mailbox;
    uint32_t primask;

    if (id >= EVENT_ID_COUNT) return ERR_RANGE;
    if (!G_event_initialized) return ERR_NOT_INIT;
    primask = __get_PRIMASK();
    __disable_irq();
    if (id == EVENT_EMERGENCY_STOP) {
        G_event_safety_latch = true;
    } else {
        mailbox = &G_event_mailboxes[id];
        if (mailbox->ready) G_event_stats.isr_coalesced++;
        mailbox->ready = true;
        mailbox->value = value;
        if (mailbox->count < UINT16_MAX) mailbox->count++;
    }
    G_event_stats.published++;
    if (primask == 0U) __enable_irq();
    return ERR_OK;
}

int Event_Subscribe(Event_ID_t id, Event_Callback_t callback)
{
    uint8_t subscriber;

    if (callback == NULL) return ERR_PARAM;
    if (id >= EVENT_ID_COUNT) return ERR_RANGE;
    if (!G_event_initialized) return ERR_NOT_INIT;
    for (subscriber = 0U; subscriber < EVENT_MAX_SUBSCRIBERS; subscriber++) {
        if (G_event_callbacks[id][subscriber] == callback) return ERR_OK;
        if (G_event_callbacks[id][subscriber] == NULL) {
            G_event_callbacks[id][subscriber] = callback;
            return ERR_OK;
        }
    }
    return ERR_BUSY;
}

int Event_Dispatch(uint8_t max_events)
{
    Event_t event;
    bool available;
    uint8_t dispatched = 0U;
    int ret;

    if ((max_events == 0U) || (max_events > EVENT_DISPATCH_LIMIT)) {
        return ERR_RANGE;
    }
    if (!G_event_initialized) return ERR_NOT_INIT;
    while (dispatched < max_events) {
        ret = take_safety_event(&event, &available);
        if (ret != ERR_OK) return ret;
        if (!available) ret = take_mailbox_event(&event, &available);
        if (ret != ERR_OK) return ret;
        if (!available) ret = take_queue_event(&event, &available);
        if (ret != ERR_OK) return ret;
        if (!available) return ERR_OK;
        if (event.timestamp_ms == 0U) {
            ret = SysTime_GetMs(&event.timestamp_ms);
            if (ret != ERR_OK) return ret;
        }
        ret = dispatch_event(&event);
        if (ret != ERR_OK) return ret;
        dispatched++;
    }
    return ERR_OK;
}

int Event_GetStats(Event_Stats_t *stats)
{
    uint32_t primask;

    if (stats == NULL) return ERR_PARAM;
    if (!G_event_initialized) return ERR_NOT_INIT;
    primask = __get_PRIMASK();
    __disable_irq();
    *stats = G_event_stats;
    if (primask == 0U) __enable_irq();
    return ERR_OK;
}
