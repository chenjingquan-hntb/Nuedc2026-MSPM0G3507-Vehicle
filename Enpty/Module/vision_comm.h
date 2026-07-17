/**
 * @file    vision_comm.h
 * @brief   MaixCAM fixed-frame vision communication module
 * @version 1.0
 * @date    2026-07-18
 *
 * @依赖层:   BSP (bsp_maixcam_uart), System (sys_event, sys_time)
 * @被依赖层: App (app_gimbal_vision, app_gimbal_runtime)
 * @硬件资源: UART1 through BSP only
 *
 * @note    Pixel coordinates use image convention: right/down are positive.
 * @warning A valid fresh frame is required before SelfTest succeeds.
 */

#ifndef VISION_COMM_H
#define VISION_COMM_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VISION_COMM_FRAME_SIZE 16U

typedef struct {
    int16_t error_x_px;
    int16_t error_y_px;
    uint16_t sequence;
    uint16_t source_age_ms;
    uint8_t confidence;
    uint32_t received_ms;
    bool valid;
} VisionComm_Target_t;

typedef struct {
    bool initialized;
    bool frame_seen;
    bool online;
    bool stale;
    bool target_valid;
    uint16_t last_sequence;
    uint32_t last_frame_ms;
    uint32_t valid_frames;
    uint32_t bytes_received;
    uint32_t header_errors;
    uint32_t crc_errors;
    uint32_t version_errors;
    uint32_t range_errors;
    uint32_t duplicate_frames;
    uint32_t dropped_frames;
    uint32_t stale_count;
} VisionComm_Status_t;

int VisionComm_Init(void);
int VisionComm_DeInit(void);
int VisionComm_SelfTest(void);
int VisionComm_Service(void);
int VisionComm_GetTarget(VisionComm_Target_t *target);
int VisionComm_GetStatus(VisionComm_Status_t *status);

#ifdef INCLUDE_TESTS
int VisionComm_TestProcessBytes(const uint8_t *data, uint16_t length,
                                uint32_t now_ms);
int VisionComm_TestUpdateStale(uint32_t now_ms);
#endif

#ifdef __cplusplus
}
#endif

#endif /* VISION_COMM_H */
