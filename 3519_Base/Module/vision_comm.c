/**
 * @file    vision_comm.c
 * @brief   MaixCAM fixed-frame vision communication module
 * @version 1.0
 * @date    2026-07-18
 */

#include "vision_comm.h"

#include <limits.h>
#include <stddef.h>

#include "BSP/bsp_maixcam_uart.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "System/sys_event.h"
#include "System/sys_time.h"

#define VISION_HEADER_0       0xA5U
#define VISION_HEADER_1       0x5AU
#define VISION_VERSION        0x01U
#define VISION_FLAG_VALID     0x01U
#define VISION_CRC_DATA_SIZE 14U
#define VISION_CRC_POLY       0x1021U
#define VISION_CRC_INIT       0xFFFFU

static uint8_t G_vision_frame[VISION_COMM_FRAME_SIZE];
static uint8_t G_vision_frame_index;
static VisionComm_Target_t G_vision_target;
static VisionComm_Status_t G_vision_status;
static bool G_vision_sequence_resync_allowed;

/** @brief Decode one little-endian unsigned 16-bit value. */
static int read_u16_le(const uint8_t *data, uint16_t *value)
{
    if ((data == NULL) || (value == NULL)) return ERR_PARAM;
    *value = (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8U));
    return ERR_OK;
}

/** @brief Decode one little-endian signed 16-bit value. */
static int read_i16_le(const uint8_t *data, int16_t *value)
{
    uint16_t raw;
    int ret;

    if ((data == NULL) || (value == NULL)) return ERR_PARAM;
    ret = read_u16_le(data, &raw);
    if (ret != ERR_OK) return ret;
    *value = (int16_t)raw;
    return ERR_OK;
}

/** @brief Calculate CRC16-CCITT-FALSE over a bounded byte range. */
static int calculate_crc(const uint8_t *data, uint16_t length,
                         uint16_t *result)
{
    uint16_t crc = VISION_CRC_INIT;
    uint16_t index;
    uint8_t bit;

    if ((data == NULL) || (result == NULL)) return ERR_PARAM;
    if (length == 0U) return ERR_RANGE;
    for (index = 0U; index < length; index++) {
        crc ^= (uint16_t)data[index] << 8U;
        for (bit = 0U; bit < 8U; bit++) {
            crc = (crc & 0x8000U) ?
                (uint16_t)((crc << 1U) ^ VISION_CRC_POLY) :
                (uint16_t)(crc << 1U);
        }
    }
    *result = crc;
    return ERR_OK;
}

/** @brief Reject payload values outside configured camera-safe bounds. */
static int validate_payload(int16_t error_x, int16_t error_y,
                            uint16_t source_age, uint8_t confidence)
{
    int32_t error_x_abs = error_x;
    int32_t error_y_abs = error_y;

    if (error_x_abs < 0) error_x_abs = -error_x_abs;
    if (error_y_abs < 0) error_y_abs = -error_y_abs;
    if ((error_x_abs > VISION_ERROR_X_ABS_MAX_PX) ||
        (error_y_abs > VISION_ERROR_Y_ABS_MAX_PX)) return ERR_RANGE;
    if (source_age > VISION_SOURCE_AGE_MAX_MS) return ERR_RANGE;
    if (confidence > 100U) return ERR_RANGE;
    return ERR_OK;
}

/** @brief Validate modular sequence progression and count dropped frames. */
static int update_sequence(uint16_t sequence, bool *accept)
{
    uint16_t delta;

    if (accept == NULL) return ERR_PARAM;
    *accept = true;
    if (!G_vision_status.frame_seen || G_vision_sequence_resync_allowed) {
        return ERR_OK;
    }
    delta = (uint16_t)(sequence - G_vision_status.last_sequence);
    if (delta == 0U) {
        G_vision_status.duplicate_frames++;
        *accept = false;
        return ERR_OK;
    }
    if (delta > INT16_MAX) {
        G_vision_status.range_errors++;
        *accept = false;
        return ERR_OK;
    }
    if (delta > 1U) G_vision_status.dropped_frames += (uint32_t)(delta - 1U);
    return ERR_OK;
}

/** @brief Publish frame and target-loss transitions without blocking parsing. */
static int publish_target_events(bool was_valid)
{
    int first_error = ERR_OK;
    int ret = Event_PublishValue(EVENT_VISION_FRAME_READY,
                                 G_vision_target.sequence);

    if (ret != ERR_OK) first_error = ret;
    if (was_valid && !G_vision_target.valid) {
        ret = Event_PublishValue(EVENT_VISION_TARGET_LOST,
                                 G_vision_target.sequence);
        if ((ret != ERR_OK) && (first_error == ERR_OK)) first_error = ret;
    }
    return first_error;
}

/** @brief Commit one validated frame into the public target snapshot. */
static int accept_frame(uint32_t now_ms)
{
    uint16_t sequence;
    int16_t error_x;
    int16_t error_y;
    uint16_t source_age;
    uint8_t confidence = G_vision_frame[12U];
    bool was_valid = G_vision_target.valid;
    bool accept;
    int ret = read_u16_le(&G_vision_frame[4U], &sequence);

    if (ret != ERR_OK) return ret;
    ret = read_i16_le(&G_vision_frame[6U], &error_x);
    if (ret != ERR_OK) return ret;
    ret = read_i16_le(&G_vision_frame[8U], &error_y);
    if (ret != ERR_OK) return ret;
    ret = read_u16_le(&G_vision_frame[10U], &source_age);
    if (ret != ERR_OK) return ret;
    ret = validate_payload(error_x, error_y, source_age, confidence);
    if (ret != ERR_OK) {
        G_vision_status.range_errors++;
        return ret;
    }
    ret = update_sequence(sequence, &accept);
    if ((ret != ERR_OK) || !accept) return ret;
    G_vision_target.error_x_px = error_x;
    G_vision_target.error_y_px = error_y;
    G_vision_target.sequence = sequence;
    G_vision_target.source_age_ms = source_age;
    G_vision_target.confidence = confidence;
    G_vision_target.received_ms = now_ms;
    G_vision_target.valid =
        ((G_vision_frame[3U] & VISION_FLAG_VALID) != 0U) &&
        (confidence >= VISION_CONTROL_CONFIDENCE_MIN) &&
        (source_age <= VISION_CONTROL_SOURCE_AGE_MAX_MS);
    G_vision_status.frame_seen = true;
    G_vision_status.online = true;
    G_vision_status.stale = false;
    G_vision_status.target_valid = G_vision_target.valid;
    G_vision_status.last_sequence = sequence;
    G_vision_status.last_frame_ms = now_ms;
    G_vision_status.valid_frames++;
    G_vision_sequence_resync_allowed = false;
    (void)publish_target_events(was_valid);
    return ERR_OK;
}

/** @brief Validate protocol version, flags, reserved byte, CRC, and payload. */
static int validate_frame(uint32_t now_ms)
{
    uint16_t expected_crc;
    uint16_t received_crc;
    int ret;

    if (G_vision_frame[2U] != VISION_VERSION) {
        G_vision_status.version_errors++;
        return ERR_COMM_PARSE;
    }
    if (((G_vision_frame[3U] & (uint8_t)~VISION_FLAG_VALID) != 0U) ||
        (G_vision_frame[13U] != 0U)) {
        G_vision_status.range_errors++;
        return ERR_RANGE;
    }
    ret = calculate_crc(G_vision_frame, VISION_CRC_DATA_SIZE, &expected_crc);
    if (ret != ERR_OK) return ret;
    ret = read_u16_le(&G_vision_frame[14U], &received_crc);
    if (ret != ERR_OK) return ret;
    if (received_crc != expected_crc) {
        G_vision_status.crc_errors++;
        return ERR_CRC;
    }
    return accept_frame(now_ms);
}

/** @brief Preserve any embedded next header after a rejected candidate. */
static int resync_candidate(void)
{
    uint8_t source;
    uint8_t target;

    for (source = 1U; source < (VISION_COMM_FRAME_SIZE - 1U); source++) {
        if ((G_vision_frame[source] == VISION_HEADER_0) &&
            (G_vision_frame[source + 1U] == VISION_HEADER_1)) {
            G_vision_frame_index = (uint8_t)(VISION_COMM_FRAME_SIZE - source);
            for (target = 0U; target < G_vision_frame_index; target++) {
                G_vision_frame[target] = G_vision_frame[source + target];
            }
            return ERR_OK;
        }
    }
    if (G_vision_frame[VISION_COMM_FRAME_SIZE - 1U] == VISION_HEADER_0) {
        G_vision_frame[0U] = VISION_HEADER_0;
        G_vision_frame_index = 1U;
    } else {
        G_vision_frame_index = 0U;
    }
    return ERR_OK;
}

/** @brief Feed one byte into the sliding fixed-frame parser. */
static int process_byte(uint8_t byte, uint32_t now_ms)
{
    int ret;

    if (G_vision_frame_index == 0U) {
        if (byte == VISION_HEADER_0) {
            G_vision_frame[0U] = byte;
            G_vision_frame_index = 1U;
        } else {
            G_vision_status.header_errors++;
        }
        return ERR_OK;
    }
    if (G_vision_frame_index == 1U) {
        if (byte == VISION_HEADER_1) {
            G_vision_frame[1U] = byte;
            G_vision_frame_index = 2U;
        } else if (byte != VISION_HEADER_0) {
            G_vision_frame_index = 0U;
            G_vision_status.header_errors++;
        }
        return ERR_OK;
    }
    G_vision_frame[G_vision_frame_index++] = byte;
    if (G_vision_frame_index < VISION_COMM_FRAME_SIZE) return ERR_OK;
    ret = validate_frame(now_ms);
    G_vision_frame_index = 0U;
    if (ret != ERR_OK) (void)resync_candidate();
    return ERR_OK;
}

/** @brief Feed a bounded byte span into the parser at a known timestamp. */
static int process_bytes_at(const uint8_t *data, uint16_t length,
                            uint32_t now_ms)
{
    uint16_t index;
    int ret;

    if (data == NULL) return ERR_PARAM;
    if (length == 0U) return ERR_RANGE;
    if (!G_vision_status.initialized) return ERR_NOT_INIT;
    for (index = 0U; index < length; index++) {
        ret = process_byte(data[index], now_ms);
        if (ret != ERR_OK) return ret;
    }
    G_vision_status.bytes_received += length;
    return ERR_OK;
}

/** @brief Update online and stale state at a deterministic timestamp. */
static int update_stale_at(uint32_t now_ms)
{
    bool stale;

    if (!G_vision_status.initialized) return ERR_NOT_INIT;
    stale = ((now_ms - G_vision_status.last_frame_ms) >
             VISION_FRAME_STALE_TIMEOUT_MS);
    if (stale && !G_vision_status.stale) {
        G_vision_status.stale_count++;
        G_vision_sequence_resync_allowed = true;
        (void)Event_PublishValue(EVENT_VISION_STALE,
                                 G_vision_status.last_sequence);
    }
    G_vision_status.stale = stale;
    G_vision_status.online = G_vision_status.frame_seen && !stale;
    if (stale) {
        G_vision_target.valid = false;
        G_vision_status.target_valid = false;
    }
    return ERR_OK;
}

/** @brief Drain a bounded amount of UART data during one service release. */
static int drain_rx_at(uint32_t now_ms)
{
    uint8_t data[VISION_SERVICE_READ_CHUNK_SIZE];
    uint16_t length;
    uint16_t processed = 0U;
    int ret;

    while (processed < VISION_SERVICE_MAX_BYTES) {
        ret = BSP_MaixcamUART_ReadAvailable(data, sizeof(data), &length);
        if (ret == ERR_BUSY) return ERR_OK;
        if (ret != ERR_OK) return ret;
        ret = process_bytes_at(data, length, now_ms);
        if (ret != ERR_OK) return ret;
        processed = (uint16_t)(processed + length);
        if (length < sizeof(data)) return ERR_OK;
    }
    return ERR_OK;
}

/** @brief Initialize parser state without taking ownership of the BSP. */
int VisionComm_Init(void)
{
    uint32_t now_ms;
    int ret;

    if (G_vision_status.initialized) return ERR_BUSY;
    ret = SysTime_GetMs(&now_ms);
    if (ret != ERR_OK) return ret;
    G_vision_frame_index = 0U;
    G_vision_target = (VisionComm_Target_t){0};
    G_vision_status = (VisionComm_Status_t){0};
    G_vision_sequence_resync_allowed = true;
    G_vision_status.initialized = true;
    G_vision_status.last_frame_ms = now_ms;
    return ERR_OK;
}

/** @brief Release parser state and invalidate the current target. */
int VisionComm_DeInit(void)
{
    if (!G_vision_status.initialized) return ERR_NOT_INIT;
    G_vision_status.initialized = false;
    G_vision_status.online = false;
    G_vision_target.valid = false;
    return ERR_OK;
}

/** @brief Verify the UART BSP and require one fresh valid frame. */
int VisionComm_SelfTest(void)
{
    int ret;

    if (!G_vision_status.initialized) return ERR_NOT_INIT;
    ret = BSP_MaixcamUART_SelfTest();
    if (ret != ERR_OK) return ret;
    if (!G_vision_status.frame_seen) return ERR_BUSY;
    return G_vision_status.stale ? ERR_TIMEOUT : ERR_OK;
}

/** @brief Advance UART transport, parse bytes, and update stale state. */
int VisionComm_Service(void)
{
    uint32_t now_ms;
    int ret;

    if (!G_vision_status.initialized) return ERR_NOT_INIT;
    ret = BSP_MaixcamUART_Service();
    if (ret != ERR_OK) return ret;
    ret = SysTime_GetMs(&now_ms);
    if (ret != ERR_OK) return ret;
    /* Mark a long gap before parsing so a rebooted camera can restart at 0. */
    ret = update_stale_at(now_ms);
    if (ret != ERR_OK) return ret;
    return drain_rx_at(now_ms);
}

/** @brief Copy the latest target while reporting stale or unavailable data. */
int VisionComm_GetTarget(VisionComm_Target_t *target)
{
    if (target == NULL) return ERR_PARAM;
    if (!G_vision_status.initialized) return ERR_NOT_INIT;
    if (!G_vision_status.frame_seen) return ERR_BUSY;
    *target = G_vision_target;
    return G_vision_status.stale ? ERR_TIMEOUT : ERR_OK;
}

/** @brief Copy current communication diagnostics. */
int VisionComm_GetStatus(VisionComm_Status_t *status)
{
    if (status == NULL) return ERR_PARAM;
    if (!G_vision_status.initialized) return ERR_NOT_INIT;
    *status = G_vision_status;
    return ERR_OK;
}

#ifdef INCLUDE_TESTS
/** @brief Inject deterministic bytes into the parser for host-style tests. */
int VisionComm_TestProcessBytes(const uint8_t *data, uint16_t length,
                                uint32_t now_ms)
{
    return process_bytes_at(data, length, now_ms);
}

/** @brief Advance stale evaluation to a deterministic test timestamp. */
int VisionComm_TestUpdateStale(uint32_t now_ms)
{
    return update_stale_at(now_ms);
}
#endif
