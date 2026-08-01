/**
 * @file    oled.c
 * @brief   SSD1315 OLED state machine and BMI088 data renderer
 * @version 1.0
 * @date    2026-07-13
 */

#include "oled.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "BSP/bsp_i2c.h"
#include "BSP/bsp_spi.h"
#include "Config/config_board.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "oled_font.h"

#define OLED_WIDTH_PIXELS       128U
#define OLED_PAGE_COUNT         8U
#define OLED_FRAME_BUFFER_SIZE  (OLED_WIDTH_PIXELS * OLED_PAGE_COUNT)
#define OLED_GLYPH_COLUMNS      5U
#define OLED_GLYPH_ADVANCE      6U
#define OLED_BIG_SCALE          2U
#define OLED_BIG_GLYPH_ADVANCE  (OLED_GLYPH_ADVANCE * OLED_BIG_SCALE)
#define OLED_LINE_CHARACTERS    21U
#define OLED_COMMAND_PACKET_LEN 4U
#define OLED_DATA_PACKET_LEN    (OLED_WIDTH_PIXELS + 1U)
#define OLED_LINE_RAW_MAX       4095U
#define OLED_INIT_MAX_RETRIES   3U

typedef enum {
    OLED_STATE_OFF = 0,
    OLED_STATE_POWERUP_WAIT,
    OLED_STATE_INIT_START,
    OLED_STATE_INIT_WAIT,
    OLED_STATE_READY,
    OLED_STATE_PAGE_COMMAND_START,
    OLED_STATE_PAGE_COMMAND_WAIT,
    OLED_STATE_PAGE_DATA_START,
    OLED_STATE_PAGE_DATA_WAIT,
    OLED_STATE_PAGE_ADVANCE,
    OLED_STATE_FAULT,
} Oled_State_t;

static const uint8_t k_oled_init_sequence[] = {
    0x00, 0xAE, 0x00, 0x10, 0x40, 0x81, 0xCF, 0xA1,
    0xC8, 0xA6, 0xA8, 0x3F, 0xD3, 0x00, 0xD5, 0x80,
    0xD9, 0xF1, 0xDA, 0x12, 0xDB, 0x40, 0x20, 0x02,
    0x8D, 0x14, 0xA4, 0xA6, 0xAF,
};
static const uint32_t k_powers10[] = {1U, 10U, 100U, 1000U, 10000U,
                                      100000U};

static bool G_oled_initialized = false;
static bool G_oled_refresh_requested = false;
static Oled_State_t G_oled_state = OLED_STATE_OFF;
static int G_oled_last_error = ERR_OK;
static uint16_t G_oled_wait_ticks = 0U;
static uint8_t G_oled_page = 0U;
static uint8_t G_oled_init_retries = 0U;
static uint8_t G_oled_frame_buffer[OLED_FRAME_BUFFER_SIZE];
static uint8_t G_oled_command_packet[OLED_COMMAND_PACKET_LEN];
static uint8_t G_oled_data_packet[OLED_DATA_PACKET_LEN];

static int clear_frame_buffer(void)
{
    uint16_t index;

    for (index = 0U; index < OLED_FRAME_BUFFER_SIZE; index++) {
        G_oled_frame_buffer[index] = 0U;
    }
    return ERR_OK;
}

static int set_fault(int error_code)
{
    G_oled_last_error = error_code;
    G_oled_state = OLED_STATE_FAULT;
    return error_code;
}

static int format_range_error(uint8_t whole_digits, char *output)
{
    uint8_t index;
    uint8_t length = (uint8_t)(whole_digits + 3U);

    for (index = 0U; index < length; index++) output[index] = ' ';
    output[length - 3U] = 'E';
    output[length - 2U] = 'R';
    output[length - 1U] = 'R';
    output[length] = '\0';
    return ERR_RANGE;
}

static int format_fixed_1(float value, uint8_t whole_digits, char *output)
{
    float magnitude;
    uint32_t max_scaled;
    uint32_t scaled;
    uint32_t whole;
    uint8_t index;

    if (output == NULL) return ERR_PARAM;
    if ((whole_digits == 0U) || (whole_digits > 5U)) return ERR_RANGE;

    magnitude = (value < 0.0f) ? -value : value;
    max_scaled = (k_powers10[whole_digits] * 10U) - 1U;
    if ((value != value) ||
        (magnitude > ((float)max_scaled / 10.0f))) {
        return format_range_error(whole_digits, output);
    }

    scaled = (uint32_t)((magnitude * 10.0f) + 0.5f);
    if (scaled > max_scaled) return format_range_error(whole_digits, output);
    whole = scaled / 10U;
    output[0] = (value < 0.0f) ? '-' : '+';
    for (index = 0U; index < whole_digits; index++) {
        uint8_t position = (uint8_t)(whole_digits - index);
        output[position] = (char)('0' + (whole % 10U));
        whole /= 10U;
    }
    output[whole_digits + 1U] = '.';
    output[whole_digits + 2U] = (char)('0' + (scaled % 10U));
    output[whole_digits + 3U] = '\0';
    return ERR_OK;
}

static int format_unsigned_4(uint16_t value, char *output)
{
    int8_t index;
    if (output == NULL) return ERR_PARAM;
    if (value > 9999U) return ERR_RANGE;
    for (index = 3; index >= 0; index--) {
        output[index] = (char)('0' + (value % 10U));
        value /= 10U;
    }
    output[4] = '\0';
    return ERR_OK;
}

static int validate_sensor_data(const Oled_SensorData_t *data)
{
    uint32_t status_value;
    uint8_t channel;
    if (data == NULL) return ERR_PARAM;
    if ((uint32_t)data->accel_state > (uint32_t)OLED_ACCEL_FAULT) return ERR_RANGE;
    if (data->accel_calibration_permille > 1000U) return ERR_RANGE;
    status_value = (uint32_t)data->line_status;
    if (status_value > (uint32_t)OLED_LINE_STATUS_HARDWARE_FAULT) return ERR_RANGE;
    for (channel = 0U; channel < OLED_LINE_CHANNEL_COUNT; channel++) {
        if (data->line_raw[channel] > OLED_LINE_RAW_MAX) return ERR_RANGE;
    }
    return ERR_OK;
}

static int draw_text(uint8_t page, const char *text)
{
    uint8_t glyph[OLED_GLYPH_COLUMNS];
    uint8_t x = 0U;
    uint8_t column;
    int ret;

    if (text == NULL) return ERR_PARAM;
    if (page >= OLED_PAGE_COUNT) return ERR_RANGE;

    while ((*text != '\0') && (x < OLED_WIDTH_PIXELS)) {
        ret = OledFont_GetGlyph(*text, glyph);
        if ((ret != ERR_OK) && (ret != ERR_NOT_FOUND)) return ret;
        for (column = 0U; column < OLED_GLYPH_COLUMNS; column++) {
            if (x >= OLED_WIDTH_PIXELS) break;
            G_oled_frame_buffer[(page * OLED_WIDTH_PIXELS) + x] =
                glyph[column];
            x++;
        }
        if (x < OLED_WIDTH_PIXELS) {
            G_oled_frame_buffer[(page * OLED_WIDTH_PIXELS) + x] = 0U;
            x++;
        }
        text++;
    }
    return ERR_OK;
}

/** @brief 2x 缩放绘制一行文本，水平居中，垂直跨两页。 */
static int draw_text_big(uint8_t top_page, const char *text)
{
    uint8_t glyph[OLED_GLYPH_COLUMNS];
    uint8_t char_count = 0U;
    uint8_t lower_page;
    uint16_t x_start;
    uint16_t x;
    uint8_t column;
    uint8_t pixel;
    int ret;

    if (text == NULL) return ERR_PARAM;
    if (top_page >= (OLED_PAGE_COUNT - 1U)) return ERR_RANGE;
    while (text[char_count] != '\0') char_count++;
    if ((char_count == 0U) ||
        (char_count > (OLED_WIDTH_PIXELS / OLED_BIG_GLYPH_ADVANCE))) {
        return ERR_RANGE;
    }

    x_start = (OLED_WIDTH_PIXELS -
               ((uint16_t)char_count * OLED_BIG_GLYPH_ADVANCE) -
               (OLED_BIG_SCALE - 1U)) / 2U;
    x = x_start;
    lower_page = (uint8_t)(top_page + 1U);

    while (*text != '\0') {
        ret = OledFont_GetGlyph(*text, glyph);
        if ((ret != ERR_OK) && (ret != ERR_NOT_FOUND)) return ret;
        for (column = 0U; column < OLED_GLYPH_COLUMNS; column++) {
            for (pixel = 0U; pixel < 8U; pixel++) {
                uint8_t bit = (uint8_t)(glyph[column] & (1U << pixel));
                uint8_t page;
                uint8_t row;

                if (bit == 0U) continue;
                /* 每源像素展开为 2x2 块；上下两页各存一半。 */
                page = (pixel < 4U) ? top_page : lower_page;
                row = (uint8_t)(2U * (pixel & 3U));
                G_oled_frame_buffer[(page * OLED_WIDTH_PIXELS) + x] |=
                    (uint8_t)((1U << row) | (1U << (row + 1U)));
                G_oled_frame_buffer[(page * OLED_WIDTH_PIXELS) + x + 1U] |=
                    (uint8_t)((1U << row) | (1U << (row + 1U)));
            }
            x += OLED_BIG_SCALE;
        }
        x += OLED_BIG_SCALE;  /* 字符间隔同步放大 */
        text++;
    }
    return ERR_OK;
}

/** @brief 将毫秒格式化为 "MM:SS"，超 99:59 时钳制到上限。 */
static int format_race_time(uint32_t elapsed_ms, char output[6])
{
    uint32_t total_seconds;

    if (output == NULL) return ERR_PARAM;
    total_seconds = elapsed_ms / 1000U;
    if (total_seconds > 5999U) total_seconds = 5999U;
    output[0] = (char)('0' + (total_seconds / 600U));
    output[1] = (char)('0' + ((total_seconds / 60U) % 10U));
    output[2] = ':';
    output[3] = (char)('0' + ((total_seconds % 60U) / 10U));
    output[4] = (char)('0' + (total_seconds % 10U));
    output[5] = '\0';
    return ERR_OK;
}

static int render_value_line(uint8_t page, char group, char axis,
                             float value, uint8_t whole_digits)
{
    char line[OLED_LINE_CHARACTERS + 1U];
    uint8_t index;
    int ret;

    for (index = 0U; index < OLED_LINE_CHARACTERS; index++) line[index] = ' ';
    line[OLED_LINE_CHARACTERS] = '\0';
    line[0] = group;
    line[1] = axis;
    line[2] = ' ';
    ret = format_fixed_1(value, whole_digits, &line[3]);
    if ((ret != ERR_OK) && (ret != ERR_RANGE)) return ret;
    return draw_text(page, line);
}

static int render_raw_pair(uint8_t page, uint8_t first_channel,
                           const Oled_SensorData_t *data)
{
    char line[OLED_LINE_CHARACTERS + 1U];
    uint8_t index;
    int ret;
    if (data == NULL) return ERR_PARAM;
    if ((first_channel >= OLED_LINE_CHANNEL_COUNT - 1U) ||
        ((first_channel & 1U) != 0U)) return ERR_RANGE;

    for (index = 0U; index < OLED_LINE_CHARACTERS; index++) line[index] = ' ';
    line[OLED_LINE_CHARACTERS] = '\0';
    line[0] = 'L';
    line[1] = (char)('1' + first_channel);
    line[2] = ':';
    ret = format_unsigned_4(data->line_raw[first_channel], &line[3]);
    if (ret != ERR_OK) return ret;
    line[7] = ' ';
    line[8] = 'L';
    line[9] = (char)('2' + first_channel);
    line[10] = ':';
    ret = format_unsigned_4(data->line_raw[first_channel + 1U], &line[11]);
    if (ret != ERR_OK) return ret;
    return draw_text(page, line);
}

static int get_status_character(Oled_LineStatus_t status, char *character)
{
    uint32_t status_value;
    if (character == NULL) return ERR_PARAM;
    status_value = (uint32_t)status;
    if (status_value > (uint32_t)OLED_LINE_STATUS_HARDWARE_FAULT) return ERR_RANGE;

    switch (status) {
        case OLED_LINE_STATUS_CALIBRATION_INVALID: *character = 'C'; break;
        case OLED_LINE_STATUS_VALID: *character = 'V'; break;
        case OLED_LINE_STATUS_LOST: *character = 'L'; break;
        case OLED_LINE_STATUS_WIDE_LINE: *character = 'W'; break;
        case OLED_LINE_STATUS_STALE: *character = 'S'; break;
        case OLED_LINE_STATUS_HARDWARE_FAULT: *character = 'F'; break;
        default: return ERR_RANGE;
    }
    return ERR_OK;
}

static int render_line_status(const Oled_SensorData_t *data)
{
    char line[OLED_LINE_CHARACTERS + 1U];
    char status_character;
    uint8_t index;
    int ret;
    if (data == NULL) return ERR_PARAM;
    ret = get_status_character(data->line_status, &status_character);
    if (ret != ERR_OK) return ret;
    for (index = 0U; index < OLED_LINE_CHARACTERS; index++) line[index] = ' ';
    line[OLED_LINE_CHARACTERS] = '\0';
    if ((data->line_status == OLED_LINE_STATUS_VALID) ||
        (data->line_status == OLED_LINE_STATUS_WIDE_LINE)) {
        line[0] = 'P'; line[1] = ':';
        ret = format_fixed_1((float)data->line_position_0p1_mm / 10.0f,
                             3U, &line[2]);
        if ((ret != ERR_OK) && (ret != ERR_RANGE)) return ret;
        line[8] = ' ';
        line[9] = 'M'; line[10] = ':';
        line[11] = "0123456789ABCDEF"[(data->line_mask >> 4U) & 0x0FU];
        line[12] = "0123456789ABCDEF"[data->line_mask & 0x0FU];
        line[14] = 'S'; line[15] = ':'; line[16] = status_character;
    } else {
        line[0] = 'Q'; line[1] = ':';
        ret = format_unsigned_4((uint16_t)(data->line_sequence % 10000U),
                                &line[2]);
        if (ret != ERR_OK) return ret;
        line[6] = ' ';
        line[7] = 'M'; line[8] = ':'; line[9] = '-'; line[10] = '-';
        line[12] = 'S'; line[13] = ':'; line[14] = status_character;
    }
    return draw_text(7U, line);
}

static int render_accel_state(uint8_t page, const Oled_SensorData_t *data)
{
    char line[OLED_LINE_CHARACTERS + 1U];
    uint16_t percent;
    uint8_t index;
    const char *label;

    if (data == NULL) return ERR_PARAM;
    for (index = 0U; index < OLED_LINE_CHARACTERS; index++) line[index] = ' ';
    line[OLED_LINE_CHARACTERS] = '\0';
    percent = (uint16_t)((data->accel_calibration_permille + 5U) / 10U);
    switch (data->accel_state) {
        case OLED_ACCEL_OFF:          label = "AC OFF"; break;
        case OLED_ACCEL_SETTLING:     label = "AC WAIT"; break;
        case OLED_ACCEL_CALIBRATING:  label = "AC CAL"; break;
        case OLED_ACCEL_READY:        label = "AC READY"; break;
        case OLED_ACCEL_FAULT:        label = "AC FAULT"; break;
        default: return ERR_RANGE;
    }
    for (index = 0U; (index < OLED_LINE_CHARACTERS) && (label[index] != '\0'); index++) {
        line[index] = label[index];
    }
    if (data->accel_state == OLED_ACCEL_CALIBRATING) {
        line[7U] = (char)('0' + (percent / 100U));
        line[8U] = (char)('0' + ((percent / 10U) % 10U));
        line[9U] = (char)('0' + (percent % 10U));
        line[10U] = '%';
    }
    return draw_text(page, line);
}

static int render_sensor_data(const Oled_SensorData_t *data)
{
    uint8_t page;
    int ret = validate_sensor_data(data);
    if (ret != ERR_OK) return ret;
    ret = clear_frame_buffer();
    if (ret == ERR_OK) ret = render_value_line(0U, 'A', 'X',
                                               data->accel_x_mps2, 4U);
    if (ret == ERR_OK) ret = render_value_line(1U, 'A', 'Y',
                                               data->accel_y_mps2, 4U);
    if (ret == ERR_OK) ret = render_accel_state(2U, data);
    for (page = 3U; (page < 7U) && (ret == ERR_OK); page++) {
        ret = render_raw_pair(page, (uint8_t)((page - 3U) * 2U), data);
    }
    if (ret == ERR_OK) ret = render_line_status(data);
    return ret;
}
static int start_transfer(const uint8_t *data, uint16_t length,
                          Oled_State_t wait_state)
{
    int ret;
    if (data == NULL) return ERR_PARAM;
    if (length == 0U) return ERR_RANGE;
    if (!G_oled_initialized) return ERR_NOT_INIT;
    ret = BSP_I2C_WriteAsync(OLED_I2C_ADDRESS, data, length);
    if (ret == ERR_BUSY) {
        G_oled_wait_ticks++;
        if (G_oled_wait_ticks < OLED_TRANSFER_TIMEOUT_TICKS) return ERR_OK;
        ret = BSP_I2C_Abort();
        if (ret != ERR_OK) return set_fault(ret);
        return set_fault(ERR_TIMEOUT);
    }
    if (ret != ERR_OK) return set_fault(ret);
    G_oled_wait_ticks = 0U;
    G_oled_state = wait_state;
    return ERR_OK;
}
static int wait_transfer(Oled_State_t success_state)
{
    int ret = BSP_I2C_GetResult();
    if (ret == ERR_BUSY) {
        G_oled_wait_ticks++;
        if (G_oled_wait_ticks < OLED_TRANSFER_TIMEOUT_TICKS) return ERR_OK;
        ret = BSP_I2C_Abort();
        if (ret != ERR_OK) return set_fault(ret);
        return set_fault(ERR_TIMEOUT);
    }
    if (ret != ERR_OK) return set_fault(ret);
    G_oled_wait_ticks = 0U;
    G_oled_state = success_state;
    return ERR_OK;
}
static int start_page_command(void)
{
    G_oled_command_packet[0] = 0x00U;
    G_oled_command_packet[1] = (uint8_t)(0xB0U + G_oled_page);
    G_oled_command_packet[2] = 0x00U;
    G_oled_command_packet[3] = 0x10U;
    return start_transfer(G_oled_command_packet, OLED_COMMAND_PACKET_LEN,
                          OLED_STATE_PAGE_COMMAND_WAIT);
}

static int start_page_data(void)
{
    uint16_t column;

    G_oled_data_packet[0] = 0x40U;
    for (column = 0U; column < OLED_WIDTH_PIXELS; column++) {
        G_oled_data_packet[column + 1U] =
            G_oled_frame_buffer[(G_oled_page * OLED_WIDTH_PIXELS) + column];
    }
    return start_transfer(G_oled_data_packet, OLED_DATA_PACKET_LEN,
                          OLED_STATE_PAGE_DATA_WAIT);
}

static int advance_page(void)
{
    G_oled_page++;
    if (G_oled_page >= OLED_PAGE_COUNT) {
        G_oled_refresh_requested = false;
        G_oled_state = OLED_STATE_READY;
    } else {
        G_oled_state = OLED_STATE_PAGE_COMMAND_START;
    }
    return ERR_OK;
}

int Oled_Init(void)
{
    uint32_t blocking_cycles;
    int ret;

    if (G_oled_initialized) return ERR_BUSY;

    ret = BSP_I2C_SelfTest();
    if (ret != ERR_OK) return ret;
    ret = clear_frame_buffer();
    if (ret != ERR_OK) return ret;
    G_oled_initialized = true;
    G_oled_refresh_requested = false;
    G_oled_last_error = ERR_OK;
    G_oled_wait_ticks = 0U;
    G_oled_page = 0U;
    G_oled_init_retries = OLED_INIT_MAX_RETRIES;
    G_oled_state = OLED_STATE_POWERUP_WAIT;

    blocking_cycles = 0U;
    while ((G_oled_state != OLED_STATE_READY) &&
           (G_oled_state != OLED_STATE_FAULT)) {
        (void)Oled_Service();
        BSP_Delay_cycles(80000);  /* ~1ms @ 80MHz, 让出时间给 I2C ISR */
        blocking_cycles++;
        if (blocking_cycles >= OLED_INIT_BLOCKING_CYCLES) {
            G_oled_last_error = ERR_TIMEOUT;
            G_oled_state = OLED_STATE_FAULT;
            break;
        }
    }

    if (G_oled_state == OLED_STATE_FAULT) {
        G_oled_initialized = false;
        return G_oled_last_error;
    }
    return ERR_OK;
}

int Oled_DeInit(void)
{
    int ret;

    if (!G_oled_initialized) return ERR_NOT_INIT;

    ret = BSP_I2C_Abort();
    if (ret != ERR_OK) return ret;
    G_oled_initialized = false;
    G_oled_refresh_requested = false;
    G_oled_state = OLED_STATE_OFF;
    G_oled_last_error = ERR_OK;
    return ERR_OK;
}

int Oled_SelfTest(void)
{
    if (!G_oled_initialized) return ERR_NOT_INIT;
    if (G_oled_state == OLED_STATE_FAULT) return G_oled_last_error;
    if (G_oled_state != OLED_STATE_READY) return ERR_BUSY;
    return ERR_OK;
}

int Oled_ShowImuRaw(const Oled_ImuData_t *data)
{
    int ret;

    if (data == NULL) return ERR_PARAM;
    if (!G_oled_initialized) return ERR_NOT_INIT;
    if (G_oled_state == OLED_STATE_FAULT) return G_oled_last_error;
    if ((G_oled_state != OLED_STATE_READY) || G_oled_refresh_requested) {
        return ERR_BUSY;
    }

    ret = clear_frame_buffer();
    if (ret == ERR_OK) ret = draw_text(0U, "BMI088 RAW");
    if (ret == ERR_OK) ret = render_value_line(1U, 'A', 'X',
                                               data->accel_x_mg, 5U);
    if (ret == ERR_OK) ret = render_value_line(2U, 'A', 'Y',
                                               data->accel_y_mg, 5U);
    if (ret == ERR_OK) ret = render_value_line(3U, 'A', 'Z',
                                               data->accel_z_mg, 5U);
    if (ret == ERR_OK) ret = render_value_line(4U, 'G', 'X',
                                               data->gyro_x_dps, 4U);
    if (ret == ERR_OK) ret = render_value_line(5U, 'G', 'Y',
                                               data->gyro_y_dps, 4U);
    if (ret == ERR_OK) ret = render_value_line(6U, 'G', 'Z',
                                               data->gyro_z_dps, 4U);
    if (ret == ERR_OK) ret = draw_text(7U, "A MG G DPS");
    if (ret != ERR_OK) return ret;
    G_oled_refresh_requested = true;
    return ERR_OK;
}

int Oled_ShowSensorData(const Oled_SensorData_t *data)
{
    int ret = validate_sensor_data(data);
    if (ret != ERR_OK) return ret;
    if (!G_oled_initialized) return ERR_NOT_INIT;
    if (G_oled_state == OLED_STATE_FAULT) return G_oled_last_error;
    if ((G_oled_state != OLED_STATE_READY) || G_oled_refresh_requested) {
        return ERR_BUSY;
    }

    ret = render_sensor_data(data);
    if (ret != ERR_OK) return ret;
    G_oled_refresh_requested = true;
    return ERR_OK;
}

int Oled_ShowMenu(const char *lines[8])
{
    uint8_t page;
    int ret;

    if (lines == NULL) return ERR_PARAM;
    if (!G_oled_initialized) return ERR_NOT_INIT;
    if (G_oled_state == OLED_STATE_FAULT) return G_oled_last_error;
    if ((G_oled_state != OLED_STATE_READY) || G_oled_refresh_requested) {
        return ERR_BUSY;
    }

    ret = clear_frame_buffer();
    for (page = 0U; (page < 8U) && (ret == ERR_OK); page++) {
        if (lines[page] != NULL) {
            ret = draw_text(page, lines[page]);
        }
    }
    if (ret != ERR_OK) return ret;
    G_oled_refresh_requested = true;
    return ERR_OK;
}

int Oled_ShowRaceTimer(uint32_t elapsed_ms, bool finished)
{
    char time_text[6];
    int ret;

    if (!G_oled_initialized) return ERR_NOT_INIT;
    if (G_oled_state == OLED_STATE_FAULT) return G_oled_last_error;
    if ((G_oled_state != OLED_STATE_READY) || G_oled_refresh_requested) {
        return ERR_BUSY;
    }

    ret = format_race_time(elapsed_ms, time_text);
    if (ret != ERR_OK) return ret;
    ret = clear_frame_buffer();
    if (ret == ERR_OK) ret = draw_text(0U, "Q1 RACE TIME");
    if (ret == ERR_OK) ret = draw_text_big(1U, time_text);
    if (ret == ERR_OK) ret = draw_text(6U, finished ? "FINISHED" : "RUNNING");
    if (ret != ERR_OK) return ret;
    G_oled_refresh_requested = true;
    return ERR_OK;
}

#ifdef INCLUDE_TESTS
int Oled_TestRenderSensorData(const Oled_SensorData_t *data)
{
    return render_sensor_data(data);
}
#endif

static int init_failed_retry(int error_code)
{
    if (G_oled_init_retries > 0U) {
        G_oled_init_retries--;
        (void)BSP_I2C_Abort();
        G_oled_wait_ticks = 0U;
        G_oled_state = OLED_STATE_POWERUP_WAIT;
        return ERR_OK;
    }
    return set_fault(error_code);
}

int Oled_Service(void)
{
    int ret;

    if (!G_oled_initialized) return ERR_NOT_INIT;

    switch (G_oled_state) {
        case OLED_STATE_POWERUP_WAIT:
            G_oled_wait_ticks++;
            if (G_oled_wait_ticks >= OLED_POWERUP_DELAY_TICKS) {
                G_oled_wait_ticks = 0U;
                G_oled_state = OLED_STATE_INIT_START;
            }
            return ERR_OK;
        case OLED_STATE_INIT_START:
            ret = start_transfer(k_oled_init_sequence,
                (uint16_t)sizeof(k_oled_init_sequence), OLED_STATE_INIT_WAIT);
            if (ret != ERR_OK) return init_failed_retry(ret);
            return ERR_OK;
        case OLED_STATE_INIT_WAIT:
            ret = BSP_I2C_GetResult();
            if (ret == ERR_BUSY) {
                G_oled_wait_ticks++;
                if (G_oled_wait_ticks < OLED_TRANSFER_TIMEOUT_TICKS) return ERR_OK;
                ret = BSP_I2C_Abort();
                if (ret != ERR_OK) return init_failed_retry(ret);
                return init_failed_retry(ERR_TIMEOUT);
            }
            if (ret != ERR_OK) return init_failed_retry(ret);
            G_oled_wait_ticks = 0U;
            G_oled_state = OLED_STATE_READY;
            return ERR_OK;
        case OLED_STATE_READY:
            if (G_oled_refresh_requested) {
                G_oled_page = 0U;
                G_oled_state = OLED_STATE_PAGE_COMMAND_START;
            }
            return ERR_OK;
        case OLED_STATE_PAGE_COMMAND_START:
            return start_page_command();
        case OLED_STATE_PAGE_COMMAND_WAIT:
            return wait_transfer(OLED_STATE_PAGE_DATA_START);
        case OLED_STATE_PAGE_DATA_START:
            return start_page_data();
        case OLED_STATE_PAGE_DATA_WAIT:
            return wait_transfer(OLED_STATE_PAGE_ADVANCE);
        case OLED_STATE_PAGE_ADVANCE:
            return advance_page();
        case OLED_STATE_FAULT:
            return G_oled_last_error;
        default:
            return ERR_NOT_INIT;
    }
}
