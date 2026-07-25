/**
 * @file    encoder.h
 * @brief   Dual wheel encoder sampling and event publication module
 * @version 1.0
 * @date    2026-07-23
 */

#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ENCODER_AXIS_LEFT = 0,
    ENCODER_AXIS_RIGHT,
    ENCODER_AXIS_COUNT,
} Encoder_Axis_t;

typedef struct {
    int64_t total_count;
    int32_t delta_count;
    uint32_t sequence;
} Encoder_AxisData_t;

typedef struct {
    Encoder_AxisData_t axis[ENCODER_AXIS_COUNT];
} Encoder_Data_t;

/** @brief Initialize the left QEI, right capture decoder, and snapshots. */
int Encoder_Init(void);

/** @brief Stop both encoder acquisition paths and clear availability. */
int Encoder_DeInit(void);

/** @brief Verify module state and both encoder acquisition paths. */
int Encoder_SelfTest(void);

/** @brief Sample both encoders and publish signed per-period deltas. */
int Encoder_Service(void);

/** @brief Copy the most recent dual-encoder snapshot. */
int Encoder_GetData(Encoder_Data_t *data);

#ifdef __cplusplus
}
#endif

#endif /* ENCODER_H */
