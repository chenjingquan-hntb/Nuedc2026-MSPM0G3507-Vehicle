/**
 * @file    sys_event.h
 * @brief   Fixed-capacity task queue and ISR mailbox event service
 * @version 1.0
 * @date    2026-07-15
 */

#ifndef SYS_EVENT_H
#define SYS_EVENT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define EVENT_PAYLOAD_SIZE        8U
#define EVENT_QUEUE_CAPACITY     32U
#define EVENT_MAX_SUBSCRIBERS     2U
#define EVENT_DISPATCH_LIMIT      8U

typedef enum {
    EVENT_SYSTEM_READY = 0,
    EVENT_SELF_TEST_FAILED,
    EVENT_SENSOR_READY,
    EVENT_SENSOR_FAULT,
    EVENT_COMM_LOST,
    EVENT_SCHED_OVERLOAD,
    EVENT_HEALTH_STALE,
    EVENT_EMERGENCY_STOP,
    EVENT_ARM_REQUEST,
    EVENT_START_REQUEST,
    EVENT_STOP_REQUEST,
    EVENT_RESET_REQUEST,
   EVENT_STRATEGY_FAULT,
   EVENT_APP_STATE_CHANGED,
   EVENT_DRIVE_MOTOR_FAULT,
   EVENT_DRIVE_MOTOR_STALE,
   EVENT_ENCODER_LEFT_UPDATE,
   EVENT_ENCODER_RIGHT_UPDATE,
   EVENT_VISION_FRAME_READY,
    EVENT_VISION_TARGET_LOST,
    EVENT_VISION_STALE,
    EVENT_ID_COUNT,
} Event_ID_t;

typedef struct {
    Event_ID_t id;
    uint32_t timestamp_ms;
    uint8_t payload[EVENT_PAYLOAD_SIZE];
    uint8_t payload_length;
} Event_t;

typedef void (*Event_Callback_t)(const Event_t *event);

typedef struct {
    uint32_t published;
    uint32_t dispatched;
    uint32_t dropped;
    uint32_t isr_coalesced;
    uint16_t queue_high_watermark;
    uint16_t queue_count;
} Event_Stats_t;

int Event_Init(void);
int Event_Publish(const Event_t *event);
int Event_PublishValue(Event_ID_t id, uint32_t value);
int Event_PublishFromISR(Event_ID_t id, uint32_t value);
int Event_Subscribe(Event_ID_t id, Event_Callback_t callback);
int Event_Dispatch(uint8_t max_events);
int Event_GetStats(Event_Stats_t *stats);

#ifdef __cplusplus
}
#endif

#endif /* SYS_EVENT_H */
