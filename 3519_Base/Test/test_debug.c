/**
 * @file  test_debug.c
 * @brief JustFloat frame encoding tests
 */

#ifdef INCLUDE_TESTS

#include "test_debug.h"

#include <stddef.h>
#include <stdint.h>

#include "Config/config_errors.h"
#include "System/sys_debug.h"

static int test_entry_checks(void)
{
    float value = 1.0f;
    uint8_t frame[8];
    uint16_t length;

    if (Debug_TestEncodeFloat(NULL, 1U, frame, sizeof(frame), &length)
        != ERR_PARAM) return ERR_FAULT;
    if (Debug_TestEncodeFloat(&value, 0U, frame, sizeof(frame), &length)
        != ERR_RANGE) return ERR_FAULT;
    if (Debug_TestEncodeFloat(&value, 1U, frame, 7U, &length)
        != ERR_RANGE) return ERR_FAULT;
    return ERR_OK;
}

static int test_frame_bytes(void)
{
    static const float k_values[2] = {1.0f, -2.5f};
    static const uint8_t k_expected[12] = {
        0x00U, 0x00U, 0x80U, 0x3FU, 0x00U, 0x00U, 0x20U, 0xC0U,
        0x00U, 0x00U, 0x80U, 0x7FU,
    };
    uint8_t frame[sizeof(k_expected)];
    uint16_t length;
    uint8_t index;
    int ret = Debug_TestEncodeFloat(k_values, 2U, frame, sizeof(frame), &length);

    if (ret != ERR_OK) return ret;
    if (length != sizeof(k_expected)) return ERR_FAULT;
    for (index = 0U; index < sizeof(k_expected); index++) {
        if (frame[index] != k_expected[index]) return ERR_FAULT;
    }
    return ERR_OK;
}

int Test_Debug_RunAll(void)
{
    int ret = test_entry_checks();

    if (ret == ERR_OK) ret = test_frame_bytes();
    return ret;
}

#endif /* INCLUDE_TESTS */
