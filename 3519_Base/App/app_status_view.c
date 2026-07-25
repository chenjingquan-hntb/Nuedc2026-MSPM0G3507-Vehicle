/**
 * @file    app_status_view.c
 * @brief   OLED page builders for system overview and vehicle diagnostics
 * @version 1.0
 * @date    2026-07-25
 */

#include "app_status_view.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "App/app_fsm.h"
#include "App/app_health.h"
#include "App/app_vehicle_test.h"
#include "Config/config_errors.h"

#define APP_STATUS_LINE_COUNT      OLED_TEXT_PAGE_LINE_COUNT
#define APP_STATUS_LINE_CHARACTERS 21U

static char G_status_lines[APP_STATUS_LINE_COUNT]
                          [APP_STATUS_LINE_CHARACTERS + 1U];

static int clear_lines(void)
{
    uint8_t line;

    for (line = 0U; line < APP_STATUS_LINE_COUNT; line++) {
        G_status_lines[line][0U] = '\0';
    }
    return ERR_OK;
}

static int set_line(uint8_t line, const char *text)
{
    uint8_t column = 0U;

    if (text == NULL) return ERR_PARAM;
    if (line >= APP_STATUS_LINE_COUNT) return ERR_RANGE;
    while ((text[column] != '\0') &&
           (column < APP_STATUS_LINE_CHARACTERS)) {
        G_status_lines[line][column] = text[column];
        column++;
    }
    G_status_lines[line][column] = '\0';
    return ERR_OK;
}

static int append_text(uint8_t line, uint8_t *column, const char *text)
{
    uint8_t index = 0U;

    if ((column == NULL) || (text == NULL)) return ERR_PARAM;
    if ((line >= APP_STATUS_LINE_COUNT) ||
        (*column > APP_STATUS_LINE_CHARACTERS)) return ERR_RANGE;
    while ((text[index] != '\0') &&
           (*column < APP_STATUS_LINE_CHARACTERS)) {
        G_status_lines[line][*column] = text[index];
        (*column)++;
        index++;
    }
    G_status_lines[line][*column] = '\0';
    return ERR_OK;
}

static int append_unsigned(uint8_t line, uint8_t *column, uint16_t value)
{
    char digits[5];
    uint8_t first = 0U;
    uint8_t index;

    if (column == NULL) return ERR_PARAM;
    if (value > 9999U) return ERR_RANGE;
    for (index = 0U; index < 4U; index++) {
        digits[3U - index] = (char)('0' + (value % 10U));
        value /= 10U;
    }
    digits[4U] = '\0';
    while ((first < 3U) && (digits[first] == '0')) first++;
    return append_text(line, column, &digits[first]);
}

static int append_signed(uint8_t line, uint8_t *column, int32_t value)
{
    uint32_t magnitude;
    uint16_t display_value;
    int ret;

    if (column == NULL) return ERR_PARAM;
    magnitude = (value < 0) ? (uint32_t)(-(int64_t)value) : (uint32_t)value;
    if (magnitude > 9999U) magnitude = 9999U;
    ret = append_text(line, column, (value < 0) ? "-" : "+");
    if (ret != ERR_OK) return ret;
    display_value = (uint16_t)magnitude;
    return append_unsigned(line, column, display_value);
}

static int append_fixed_1(uint8_t line, uint8_t *column, float value)
{
    uint32_t scaled;
    uint16_t whole;
    uint8_t fraction;
    int ret;

    if (column == NULL) return ERR_PARAM;
    if (value != value) return ERR_RANGE;
    if (value > 999.9f) value = 999.9f;
    if (value < -999.9f) value = -999.9f;
    scaled = (uint32_t)(((value < 0.0f ? -value : value) * 10.0f) + 0.5f);
    whole = (uint16_t)(scaled / 10U);
    fraction = (uint8_t)(scaled % 10U);
    ret = append_text(line, column, (value < 0.0f) ? "-" : "+");
    if (ret == ERR_OK) ret = append_unsigned(line, column, whole);
    if (ret == ERR_OK) ret = append_text(line, column, ".");
    if (ret == ERR_OK) {
        char digit[2] = {(char)('0' + fraction), '\0'};
        ret = append_text(line, column, digit);
    }
    return ret;
}

static int assign_page(Oled_TextPage_t *page)
{
    uint8_t line;

    if (page == NULL) return ERR_PARAM;
    for (line = 0U; line < APP_STATUS_LINE_COUNT; line++) {
        page->line[line] = G_status_lines[line];
    }
    return ERR_OK;
}

static int set_state_line(App_State_t state, bool valid)
{
    const char *name = "WAIT";

    if (valid) {
        if (state == APP_STATE_BOOT) name = "BOOT";
        else if (state == APP_STATE_SELF_TEST) name = "SELF TEST";
        else if (state == APP_STATE_STANDBY) name = "STANDBY";
        else if (state == APP_STATE_ARMED) name = "ARMED";
        else if (state == APP_STATE_RUNNING) name = "RUNNING";
        else if (state == APP_STATE_DEGRADED) name = "DEGRADED";
        else if (state == APP_STATE_SAFE_STOP) name = "SAFE STOP";
        else if (state == APP_STATE_FAULT) name = "FAULT";
        else return ERR_RANGE;
    }
    if (set_line(1U, "STATE:") != ERR_OK) return ERR_FAULT;
    {
        uint8_t column = 6U;
        return append_text(1U, &column, name);
    }
}

static int append_health(uint8_t line, uint8_t *column,
                         AppHealth_Component_t component,
                         const AppHealth_Status_t *status)
{
    const char *label;
    int ret;

    if ((column == NULL) || (status == NULL)) return ERR_PARAM;
    if (component >= APP_HEALTH_COMPONENT_COUNT) return ERR_RANGE;
    if (component == APP_HEALTH_COMPONENT_IMU) label = "IMU";
    else if (component == APP_HEALTH_COMPONENT_LINE_SENSOR) label = "LINE";
    else if (component == APP_HEALTH_COMPONENT_LEFT_MOTOR) label = "ML";
    else if (component == APP_HEALTH_COMPONENT_RIGHT_MOTOR) label = "MR";
    else if (component == APP_HEALTH_COMPONENT_UART) label = "UART";
    else return ERR_RANGE;
    ret = append_text(line, column, label);
    if (ret == ERR_OK) ret = append_text(line, column, ":");
    if (ret != ERR_OK) return ret;
    if (status->stale[component]) return append_text(line, column, "FAIL");
    if (status->heartbeat_seen[component]) {
        return append_text(line, column, "OK");
    }
    return append_text(line, column, "WAIT");
}

static int set_health_pair(uint8_t line, AppHealth_Component_t left_component,
                           AppHealth_Component_t right_component,
                           const AppHealth_Status_t *status)
{
    uint8_t column = 0U;
    int ret;

    if (status == NULL) return ERR_PARAM;
    if (line >= APP_STATUS_LINE_COUNT) return ERR_RANGE;
    G_status_lines[line][0U] = '\0';
    ret = append_health(line, &column, left_component, status);
    if (ret == ERR_OK) ret = append_text(line, &column, " ");
    if (ret == ERR_OK) {
        ret = append_health(line, &column, right_component, status);
    }
    return ret;
}

static int set_uart_oled_line(const AppHealth_Status_t *status)
{
    uint8_t column = 0U;
    int ret;

    if (status == NULL) return ERR_PARAM;
    G_status_lines[4U][0U] = '\0';
    ret = append_health(4U, &column, APP_HEALTH_COMPONENT_UART, status);
    if (ret == ERR_OK) ret = append_text(4U, &column, " OLED:OK");
    return ret;
}

static int build_overview_lines(void)
{
    AppHealth_Status_t health = {0};
    App_State_t state = APP_STATE_BOOT;
    bool state_valid;
    int ret;

    ret = clear_lines();
    if (ret == ERR_OK) ret = set_line(0U, "MAIN MENU");
    if (ret != ERR_OK) return ret;
    state_valid = (AppFsm_GetState(&state) == ERR_OK);
    ret = set_state_line(state, state_valid);
    if (ret != ERR_OK) return ret;
    (void)AppHealth_GetStatus(&health);
    ret = set_health_pair(2U, APP_HEALTH_COMPONENT_IMU,
                          APP_HEALTH_COMPONENT_LINE_SENSOR, &health);
    if (ret == ERR_OK) {
        ret = set_health_pair(3U, APP_HEALTH_COMPONENT_LEFT_MOTOR,
                              APP_HEALTH_COMPONENT_RIGHT_MOTOR, &health);
    }
    if (ret == ERR_OK) ret = set_uart_oled_line(&health);
    if (ret == ERR_OK) ret = set_line(6U, "UP:RUN FULL TEST");
    if (ret == ERR_OK) ret = set_line(7U, "OK:MODULE MENU");
    return ret;
}

static int render_motor(const AppVehicleTest_Status_t *status)
{
    uint8_t column;
    const char *stage_name;
    int ret;

    if (status == NULL) return ERR_PARAM;
    if (status->stage == APP_VEHICLE_TEST_STAGE_LEFT_FORWARD) {
        stage_name = "LEFT FORWARD";
    } else if (status->stage == APP_VEHICLE_TEST_STAGE_LEFT_REVERSE) {
        stage_name = "LEFT REVERSE";
    } else if (status->stage == APP_VEHICLE_TEST_STAGE_RIGHT_FORWARD) {
        stage_name = "RIGHT FORWARD";
    } else if (status->stage == APP_VEHICLE_TEST_STAGE_RIGHT_REVERSE) {
        stage_name = "RIGHT REVERSE";
    } else {
        stage_name = "MOTOR STOP";
    }
    ret = set_line(1U, stage_name);
    column = 0U;
    if (ret == ERR_OK) ret = append_text(3U, &column, "L CPS:");
    if (ret == ERR_OK) {
        ret = append_signed(3U, &column, status->motor_measured_cps[0U]);
    }
    column = 0U;
    if (ret == ERR_OK) ret = append_text(4U, &column, "R CPS:");
    if (ret == ERR_OK) {
        ret = append_signed(4U, &column, status->motor_measured_cps[1U]);
    }
    if (ret == ERR_OK) ret = set_line(6U, "KEEP WHEELS CLEAR");
    return ret;
}

static int render_imu(const AppVehicleTest_Status_t *status)
{
    uint8_t column = 0U;
    int ret;

    if (status == NULL) return ERR_PARAM;
    ret = set_line(1U, "IMU ATTITUDE");
    if (!status->attitude_valid) return set_line(3U, "WAIT FOR SOLUTION");
    if (ret == ERR_OK) ret = append_text(2U, &column, "ROLL:");
    if (ret == ERR_OK) ret = append_fixed_1(2U, &column,
                                            status->attitude.roll_deg);
    column = 0U;
    if (ret == ERR_OK) ret = append_text(3U, &column, "PITCH:");
    if (ret == ERR_OK) ret = append_fixed_1(3U, &column,
                                            status->attitude.pitch_deg);
    column = 0U;
    if (ret == ERR_OK) ret = append_text(4U, &column, "YAW:");
    if (ret == ERR_OK) ret = append_fixed_1(4U, &column,
                                            status->attitude.yaw_deg);
    return ret;
}

static int render_line_pair(uint8_t line, uint8_t first_channel,
                            const AppVehicleTest_Status_t *status)
{
    uint8_t column = 0U;
    int ret;

    if (status == NULL) return ERR_PARAM;
    if ((line >= APP_STATUS_LINE_COUNT) ||
        ((uint16_t)first_channel + 1U >= LINE_SENSOR_CHANNEL_COUNT)) {
        return ERR_RANGE;
    }
    ret = append_unsigned(line, &column, (uint16_t)first_channel + 1U);
    if (ret == ERR_OK) ret = append_text(line, &column, ":");
    if (ret == ERR_OK) {
        ret = append_unsigned(line, &column,
                              status->line_normalized[first_channel]);
    }
    if (ret == ERR_OK) ret = append_text(line, &column, " ");
    if (ret == ERR_OK) {
        ret = append_unsigned(line, &column, (uint16_t)first_channel + 2U);
    }
    if (ret == ERR_OK) ret = append_text(line, &column, ":");
    if (ret == ERR_OK) {
        ret = append_unsigned(line, &column,
                              status->line_normalized[first_channel + 1U]);
    }
    return ret;
}

static int render_line(const AppVehicleTest_Status_t *status)
{
    uint8_t column = 0U;
    int ret;

    if (status == NULL) return ERR_PARAM;
    ret = set_line(1U, status->line_valid ? "LINE NORMALIZED" :
                   "LINE NEED CAL");
    if (ret == ERR_OK) ret = render_line_pair(2U, 0U, status);
    if (ret == ERR_OK) ret = render_line_pair(3U, 2U, status);
    if (ret == ERR_OK) ret = render_line_pair(4U, 4U, status);
    if (ret == ERR_OK) ret = render_line_pair(5U, 6U, status);
    if (ret == ERR_OK) ret = append_text(6U, &column, "ERR:");
    if (ret == ERR_OK) ret = append_fixed_1(6U, &column,
                                            status->line_error);
    return ret;
}

static int render_uart(const AppVehicleTest_Status_t *status)
{
    uint8_t column = 0U;
    int ret;

    if (status == NULL) return ERR_PARAM;
    ret = set_line(1U, "UART TO PC");
    if (ret == ERR_OK) ret = set_line(3U, "SEND MOTOR/IMU/LINE");
    if (ret == ERR_OK) ret = append_text(4U, &column, "QUEUED:");
    if (ret == ERR_OK) {
        ret = append_unsigned(4U, &column, status->uart_frames_queued);
    }
    return ret;
}

static int render_result(const AppVehicleTest_Status_t *status)
{
    const char *result_text;
    uint8_t column = 0U;
    int ret;

    if (status == NULL) return ERR_PARAM;
    if (status->result == APP_VEHICLE_TEST_RESULT_PASS) result_text = "PASS";
    else if (status->result == APP_VEHICLE_TEST_RESULT_WARNING) {
        result_text = "DONE WITH WARNING";
    } else if (status->result == APP_VEHICLE_TEST_RESULT_ABORTED) {
        result_text = "ABORTED";
    } else result_text = "FAILED";
    ret = set_line(1U, result_text);
    if ((ret == ERR_OK) &&
        (status->result == APP_VEHICLE_TEST_RESULT_WARNING)) {
        ret = set_line(3U, "LINE CAL REQUIRED");
    }
    if ((ret == ERR_OK) &&
        (status->result == APP_VEHICLE_TEST_RESULT_FAILED)) {
        ret = append_text(3U, &column, "ERR:");
        if (ret == ERR_OK) ret = append_signed(3U, &column,
                                               status->last_error);
    }
    if (ret == ERR_OK) ret = set_line(6U, "UP:RUN AGAIN");
    if (ret == ERR_OK) ret = set_line(7U, "BACK:STATUS");
    return ret;
}

static int build_test_lines(const AppVehicleTest_Status_t *status)
{
    AppVehicleTest_Stage_t stage;
    int ret;

    if (status == NULL) return ERR_PARAM;
    ret = clear_lines();
    if (ret == ERR_OK) ret = set_line(0U, "FULL VEHICLE TEST");
    if (ret != ERR_OK) return ret;
    stage = status->stage;
    if ((stage >= APP_VEHICLE_TEST_STAGE_LEFT_FORWARD) &&
        (stage <= APP_VEHICLE_TEST_STAGE_MOTOR_STOP)) {
        ret = render_motor(status);
    } else if (stage == APP_VEHICLE_TEST_STAGE_IMU) {
        ret = render_imu(status);
    } else if (stage == APP_VEHICLE_TEST_STAGE_LINE) {
        ret = render_line(status);
    } else if (stage == APP_VEHICLE_TEST_STAGE_UART) {
        ret = render_uart(status);
    } else if ((stage == APP_VEHICLE_TEST_STAGE_COMPLETE) ||
               (stage == APP_VEHICLE_TEST_STAGE_FAULT)) {
        ret = render_result(status);
    } else if ((stage == APP_VEHICLE_TEST_STAGE_ARMING) ||
               (stage == APP_VEHICLE_TEST_STAGE_STARTING)) {
        ret = set_line(2U, "PREPARE MOTORS...");
    } else {
        ret = set_line(2U, "SAFE STOP / RESET");
    }
    if (status->active && (ret == ERR_OK)) {
        ret = set_line(7U, "BACK:ABORT");
    }
    return ret;
}

int AppStatusView_BuildOverview(Oled_TextPage_t *page)
{
    int ret;

    if (page == NULL) return ERR_PARAM;
    ret = build_overview_lines();
    if (ret != ERR_OK) return ret;
    return assign_page(page);
}

int AppStatusView_BuildVehicleTest(Oled_TextPage_t *page)
{
    AppVehicleTest_Status_t status;
    int ret;

    if (page == NULL) return ERR_PARAM;
    ret = AppVehicleTest_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    ret = build_test_lines(&status);
    if (ret != ERR_OK) return ret;
    return assign_page(page);
}
