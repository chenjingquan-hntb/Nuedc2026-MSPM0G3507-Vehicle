/**
 * @file  test_oled.c
 * @brief OLED sensor-page tests, excluded from production builds
 */

#ifdef INCLUDE_TESTS

#include "test_oled.h"

#include <stddef.h>

#include "Config/config_errors.h"
#include "Module/oled.h"
#include "Module/oled_font.h"

static int initialize_sample(Oled_SensorData_t *data)
{
    uint8_t channel;

    if (data == NULL) return ERR_PARAM;
    *data = (Oled_SensorData_t){0};
    data->gyro_x_dps = 123.4f;
    data->gyro_y_dps = -56.7f;
    data->gyro_z_dps = 5.6f;
    for (channel = 0U; channel < OLED_LINE_CHANNEL_COUNT; channel++) {
        data->line_raw[channel] = (uint16_t)(channel * 500U);
    }
    data->line_sequence = 12345U;
    data->line_position_0p1_mm = -420;
    data->line_mask = 0x81U;
    data->line_status = OLED_LINE_STATUS_CALIBRATION_INVALID;
    return ERR_OK;
}

static int test_invalid_parameter(void)
{
    if (Oled_ShowSensorData(NULL) != ERR_PARAM) return ERR_FAULT;
    if (Oled_ShowTextPage(NULL) != ERR_PARAM) return ERR_FAULT;
    if (Oled_TestRenderSensorData(NULL) != ERR_PARAM) return ERR_FAULT;
    return ERR_OK;
}

static int test_not_initialized(void)
{
    static const char k_line[] = "TEST";
    Oled_TextPage_t page;
    Oled_SensorData_t data;
    uint8_t line;
    int ret = initialize_sample(&data);

    if (ret != ERR_OK) return ret;
    if (Oled_ShowSensorData(&data) != ERR_NOT_INIT) return ERR_FAULT;
    for (line = 0U; line < OLED_TEXT_PAGE_LINE_COUNT; line++) {
        page.line[line] = k_line;
    }
    if (Oled_ShowTextPage(&page) != ERR_NOT_INIT) return ERR_FAULT;
    return ERR_OK;
}

static int test_all_statuses(void)
{
    Oled_SensorData_t data;
    uint8_t status;
    int ret = initialize_sample(&data);

    if (ret != ERR_OK) return ret;
    for (status = OLED_LINE_STATUS_CALIBRATION_INVALID;
         status <= OLED_LINE_STATUS_HARDWARE_FAULT; status++) {
        data.line_status = (Oled_LineStatus_t)status;
        ret = Oled_TestRenderSensorData(&data);
        if (ret != ERR_OK) return ERR_FAULT;
    }
    return ERR_OK;
}

static int test_range_validation(void)
{
    Oled_SensorData_t data;
    int ret = initialize_sample(&data);

    if (ret != ERR_OK) return ret;
    data.line_raw[7] = 4096U;
    if (Oled_TestRenderSensorData(&data) != ERR_RANGE) return ERR_FAULT;
    data.line_raw[7] = 4095U;
    data.line_status = (Oled_LineStatus_t)(OLED_LINE_STATUS_HARDWARE_FAULT + 1);
    if (Oled_TestRenderSensorData(&data) != ERR_RANGE) return ERR_FAULT;
    data.line_status = (Oled_LineStatus_t)-1;
    if (Oled_TestRenderSensorData(&data) != ERR_RANGE) return ERR_FAULT;
    return ERR_OK;
}

static int test_required_glyphs(void)
{
    static const char k_required[] =
        " +-.:0123456789ABCDEFGHIKLMNOPQRSTUVWXYZ";
    uint8_t glyph[5U];
    uint8_t index;

    for (index = 0U; k_required[index] != '\0'; index++) {
        if (OledFont_GetGlyph(k_required[index], glyph) != ERR_OK) {
            return ERR_FAULT;
        }
    }
    return ERR_OK;
}

int Test_Oled_RunAll(void)
{
    int ret = test_invalid_parameter();
    if (ret == ERR_OK) ret = test_not_initialized();
    if (ret == ERR_OK) ret = test_all_statuses();
    if (ret == ERR_OK) ret = test_range_validation();
    if (ret == ERR_OK) ret = test_required_glyphs();
    return ret;
}

#endif /* INCLUDE_TESTS */
