/**
 * @file  test_vision_comm.c
 * @brief MaixCAM vision communication deterministic tests
 */

#ifdef INCLUDE_TESTS

#include "test_vision_comm.h"

#include <stdbool.h>
#include <stddef.h>

#include "BSP/bsp_maixcam_uart.h"
#include "Config/config_errors.h"
#include "Module/vision_comm.h"
#include "System/sys_event.h"

#define TEST_HEADER_0      0xA5U
#define TEST_HEADER_1      0x5AU
#define TEST_VERSION       0x01U
#define TEST_CRC_POLY      0x1021U
#define TEST_CRC_INIT      0xFFFFU
#define TEST_CRC_DATA_SIZE 14U

/** @brief Calculate the protocol CRC independently from production code. */
static int calculate_crc(const uint8_t *data, uint16_t length,
                         uint16_t *result)
{
    uint16_t crc = TEST_CRC_INIT;
    uint16_t index;
    uint8_t bit;

    if ((data == NULL) || (result == NULL)) return ERR_PARAM;
    if (length == 0U) return ERR_RANGE;
    for (index = 0U; index < length; index++) {
        crc ^= (uint16_t)data[index] << 8U;
        for (bit = 0U; bit < 8U; bit++) {
            crc = (crc & 0x8000U) ?
                (uint16_t)((crc << 1U) ^ TEST_CRC_POLY) :
                (uint16_t)(crc << 1U);
        }
    }
    *result = crc;
    return ERR_OK;
}

/** @brief Encode one little-endian 16-bit test field. */
static int write_u16_le(uint8_t *data, uint16_t value)
{
    if (data == NULL) return ERR_PARAM;
    data[0U] = (uint8_t)(value & 0xFFU);
    data[1U] = (uint8_t)(value >> 8U);
    return ERR_OK;
}

/** @brief Build one valid baseline frame for scenario mutation. */
static int build_frame(uint8_t *frame, uint16_t sequence, int16_t error_x,
                       int16_t error_y, bool valid)
{
    uint16_t crc;

    if (frame == NULL) return ERR_PARAM;
    frame[0U] = TEST_HEADER_0;
    frame[1U] = TEST_HEADER_1;
    frame[2U] = TEST_VERSION;
    frame[3U] = valid ? 1U : 0U;
    (void)write_u16_le(&frame[4U], sequence);
    (void)write_u16_le(&frame[6U], (uint16_t)error_x);
    (void)write_u16_le(&frame[8U], (uint16_t)error_y);
    (void)write_u16_le(&frame[10U], 5U);
    frame[12U] = 80U;
    frame[13U] = 0U;
    if (calculate_crc(frame, TEST_CRC_DATA_SIZE, &crc) != ERR_OK) {
        return ERR_FAULT;
    }
    return write_u16_le(&frame[14U], crc);
}

/** @brief Recalculate CRC after mutating a test frame field. */
static int refresh_crc(uint8_t *frame)
{
    uint16_t crc;
    int ret;

    if (frame == NULL) return ERR_PARAM;
    ret = calculate_crc(frame, TEST_CRC_DATA_SIZE, &crc);
    if (ret != ERR_OK) return ret;
    return write_u16_le(&frame[14U], crc);
}

/** @brief Reset the event queue and parser between deterministic scenarios. */
static int reset_module(void)
{
    (void)VisionComm_DeInit();
    if (Event_Init() != ERR_OK) return ERR_FAULT;
    return VisionComm_Init();
}

/** @brief Verify parameter, range, and no-frame entry checks. */
static int test_entry_checks(void)
{
    VisionComm_Target_t target;
    uint8_t byte = 0U;
    int ret = reset_module();

    if (ret != ERR_OK) return ret;
    if (VisionComm_GetTarget(NULL) != ERR_PARAM) return ERR_FAULT;
    if (VisionComm_GetStatus(NULL) != ERR_PARAM) return ERR_FAULT;
    if (VisionComm_TestProcessBytes(NULL, 1U, 0U) != ERR_PARAM) {
        return ERR_FAULT;
    }
    if (VisionComm_TestProcessBytes(&byte, 0U, 0U) != ERR_RANGE) {
        return ERR_FAULT;
    }
    return (VisionComm_GetTarget(&target) == ERR_BUSY) ? ERR_OK : ERR_FAULT;
}

/** @brief Verify a frame split across two byte deliveries. */
static int test_split_frame(void)
{
    uint8_t frame[VISION_COMM_FRAME_SIZE];
    VisionComm_Target_t target;
    int ret = reset_module();

    if (ret != ERR_OK) return ret;
    (void)build_frame(frame, 1U, 120, -45, true);
    ret = VisionComm_TestProcessBytes(frame, 7U, 10U);
    if (ret != ERR_OK) return ret;
    if (VisionComm_GetTarget(&target) != ERR_BUSY) return ERR_FAULT;
    ret = VisionComm_TestProcessBytes(&frame[7U], 9U, 11U);
    if (ret != ERR_OK) return ret;
    ret = VisionComm_GetTarget(&target);
    if (ret != ERR_OK) return ret;
    if ((target.sequence != 1U) || (target.error_x_px != 120) ||
        (target.error_y_px != -45) || (target.source_age_ms != 5U) ||
        (target.received_ms != 11U) || !target.valid) return ERR_FAULT;
    return VisionComm_SelfTest();
}

/** @brief Verify back-to-back frames and sequence-gap accounting. */
static int test_sticky_and_gap(void)
{
    uint8_t stream[VISION_COMM_FRAME_SIZE * 2U];
    VisionComm_Target_t target;
    VisionComm_Status_t status;
    int ret = reset_module();

    if (ret != ERR_OK) return ret;
    (void)build_frame(&stream[0U], 10U, 10, 20, true);
    (void)build_frame(&stream[VISION_COMM_FRAME_SIZE], 12U, 30, 40, true);
    ret = VisionComm_TestProcessBytes(stream, sizeof(stream), 20U);
    if (ret != ERR_OK) return ret;
    ret = VisionComm_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    ret = VisionComm_GetTarget(&target);
    if (ret != ERR_OK) return ret;
    if ((status.valid_frames != 2U) || (status.dropped_frames != 1U) ||
        (target.sequence != 12U)) return ERR_FAULT;
    return ERR_OK;
}

/** @brief Verify CRC rejection and recovery after leading noise. */
static int test_crc_resync(void)
{
    uint8_t stream[3U + (VISION_COMM_FRAME_SIZE * 2U)];
    VisionComm_Target_t target;
    VisionComm_Status_t status;
    int ret = reset_module();

    if (ret != ERR_OK) return ret;
    stream[0U] = 0x00U;
    stream[1U] = TEST_HEADER_0;
    stream[2U] = 0x00U;
    (void)build_frame(&stream[3U], 1U, 10, 20, true);
    stream[3U + 14U] ^= 0x01U;
    (void)build_frame(&stream[3U + VISION_COMM_FRAME_SIZE],
                      2U, 50, 60, true);
    ret = VisionComm_TestProcessBytes(stream, sizeof(stream), 30U);
    if (ret != ERR_OK) return ret;
    ret = VisionComm_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    ret = VisionComm_GetTarget(&target);
    if (ret != ERR_OK) return ret;
    if ((status.crc_errors == 0U) || (target.sequence != 2U)) {
        return ERR_FAULT;
    }
    return ERR_OK;
}

/** @brief Verify duplicate suppression and pixel range rejection. */
static int test_duplicate_and_range(void)
{
    uint8_t frame[VISION_COMM_FRAME_SIZE];
    VisionComm_Target_t target;
    VisionComm_Status_t status;
    int ret = reset_module();

    if (ret != ERR_OK) return ret;
    (void)build_frame(frame, 5U, 10, 20, true);
    ret = VisionComm_TestProcessBytes(frame, sizeof(frame), 40U);
    if (ret != ERR_OK) return ret;
    (void)build_frame(frame, 5U, 99, 20, true);
    ret = VisionComm_TestProcessBytes(frame, sizeof(frame), 41U);
    if (ret != ERR_OK) return ret;
    (void)build_frame(frame, 6U, 3000, 20, true);
    ret = VisionComm_TestProcessBytes(frame, sizeof(frame), 42U);
    if (ret != ERR_OK) return ret;
    ret = VisionComm_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    ret = VisionComm_GetTarget(&target);
    if (ret != ERR_OK) return ret;
    if ((status.duplicate_frames != 1U) || (status.range_errors == 0U) ||
        (target.error_x_px != 10)) return ERR_FAULT;
    return ERR_OK;
}

/** @brief Verify uint16 sequence wrap and explicit target-loss frames. */
static int test_sequence_wrap(void)
{
    uint8_t stream[VISION_COMM_FRAME_SIZE * 2U];
    VisionComm_Target_t target;
    VisionComm_Status_t status;
    int ret = reset_module();

    if (ret != ERR_OK) return ret;
    (void)build_frame(&stream[0U], UINT16_MAX, 10, 20, true);
    (void)build_frame(&stream[VISION_COMM_FRAME_SIZE], 0U, 0, 0, false);
    ret = VisionComm_TestProcessBytes(stream, sizeof(stream), 50U);
    if (ret != ERR_OK) return ret;
    ret = VisionComm_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    ret = VisionComm_GetTarget(&target);
    if (ret != ERR_OK) return ret;
    if ((status.dropped_frames != 0U) || (target.sequence != 0U) ||
        target.valid) return ERR_FAULT;
    return ERR_OK;
}

/** @brief Verify stale communication permits sequence restart after reboot. */
static int test_sequence_restart(void)
{
    uint8_t frame[VISION_COMM_FRAME_SIZE];
    VisionComm_Target_t target;
    VisionComm_Status_t status;
    int ret = reset_module();

    if (ret != ERR_OK) return ret;
    (void)build_frame(frame, 1000U, 10, 20, true);
    ret = VisionComm_TestProcessBytes(frame, sizeof(frame), 100U);
    if (ret != ERR_OK) return ret;
    ret = VisionComm_TestUpdateStale(201U);
    if (ret != ERR_OK) return ret;
    (void)build_frame(frame, 0U, 30, 40, true);
    ret = VisionComm_TestProcessBytes(frame, sizeof(frame), 202U);
    if (ret != ERR_OK) return ret;
    ret = VisionComm_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    ret = VisionComm_GetTarget(&target);
    if (ret != ERR_OK) return ret;
    if ((target.sequence != 0U) || !target.valid || !status.online) {
        return ERR_FAULT;
    }
    return ERR_OK;
}

/** @brief Keep low-confidence and late frames online but not controllable. */
static int test_control_quality_gate(void)
{
    uint8_t frame[VISION_COMM_FRAME_SIZE];
    VisionComm_Target_t target;
    VisionComm_Status_t status;
    int ret = reset_module();

    if (ret != ERR_OK) return ret;
    (void)build_frame(frame, 1U, 10, 20, true);
    frame[12U] = 49U;
    (void)refresh_crc(frame);
    ret = VisionComm_TestProcessBytes(frame, sizeof(frame), 10U);
    if (ret != ERR_OK) return ret;
    ret = VisionComm_GetTarget(&target);
    if ((ret != ERR_OK) || target.valid) return ERR_FAULT;
    (void)build_frame(frame, 2U, 10, 20, true);
    (void)write_u16_le(&frame[10U], 101U);
    (void)refresh_crc(frame);
    ret = VisionComm_TestProcessBytes(frame, sizeof(frame), 11U);
    if (ret != ERR_OK) return ret;
    ret = VisionComm_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    ret = VisionComm_GetTarget(&target);
    if ((ret != ERR_OK) || target.valid || status.target_valid) {
        return ERR_FAULT;
    }
    return status.online ? ERR_OK : ERR_FAULT;
}

/** @brief Verify the 100 ms stale transition invalidates the target. */
static int test_stale_transition(void)
{
    uint8_t frame[VISION_COMM_FRAME_SIZE];
    VisionComm_Target_t target;
    VisionComm_Status_t status;
    int ret = reset_module();

    if (ret != ERR_OK) return ret;
    (void)build_frame(frame, 7U, 10, 20, true);
    ret = VisionComm_TestProcessBytes(frame, sizeof(frame), 100U);
    if (ret != ERR_OK) return ret;
    ret = VisionComm_TestUpdateStale(201U);
    if (ret != ERR_OK) return ret;
    ret = VisionComm_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    if ((!status.stale) || status.online || (status.stale_count != 1U)) {
        return ERR_FAULT;
    }
    if (VisionComm_GetTarget(&target) != ERR_TIMEOUT) return ERR_FAULT;
    return target.valid ? ERR_FAULT : ERR_OK;
}

/** @brief Run all deterministic VisionComm scenarios. */
int Test_VisionComm_RunAll(void)
{
    int ret = BSP_MaixcamUART_Init();

    if (ret == ERR_OK) ret = test_entry_checks();
    if (ret == ERR_OK) ret = test_split_frame();
    if (ret == ERR_OK) ret = test_sticky_and_gap();
    if (ret == ERR_OK) ret = test_crc_resync();
    if (ret == ERR_OK) ret = test_duplicate_and_range();
    if (ret == ERR_OK) ret = test_sequence_wrap();
    if (ret == ERR_OK) ret = test_sequence_restart();
    if (ret == ERR_OK) ret = test_control_quality_gate();
    if (ret == ERR_OK) ret = test_stale_transition();
    (void)VisionComm_DeInit();
    (void)BSP_MaixcamUART_DeInit();
    return ret;
}

#endif /* INCLUDE_TESTS */
