/**
 * @file    app_menu.c
 * @brief   Four-button menu and calibration/diagnostic feature routing
 * @version 1.0
 * @date    2026-07-24
 */

#include "app_menu.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "App/app_status_view.h"
#include "App/app_vehicle_test.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "Module/attitude.h"
#include "Module/button.h"
#include "Module/line_sensor.h"
#include "Module/oled.h"

#define APP_MENU_LINE_COUNT      OLED_TEXT_PAGE_LINE_COUNT
#define APP_MENU_LINE_CHARACTERS 21U
#define APP_MENU_MODULE_ITEM_COUNT 2U

typedef enum {
    APP_MENU_VIEW_ROOT = 0,
    APP_MENU_VIEW_VEHICLE_TEST,
    APP_MENU_VIEW_MODULES,
    APP_MENU_VIEW_LINE_CALIBRATION,
    APP_MENU_VIEW_IMU_ATTITUDE,
} AppMenu_View_t;

static char G_menu_lines[APP_MENU_LINE_COUNT][APP_MENU_LINE_CHARACTERS + 1U];
static AppMenu_View_t G_menu_view;
static uint8_t G_menu_module_selection;
static bool G_menu_page_dirty;
static bool G_menu_initialized;
#ifdef INCLUDE_TESTS
static bool G_menu_test_oled_override;
static int G_menu_test_oled_result;
static uint32_t G_menu_test_oled_calls;
#endif

static int clear_page(void)
{
    uint8_t line;

    /* The OLED clears its framebuffer, so padding spaces only waste CPU time. */
    for (line = 0U; line < APP_MENU_LINE_COUNT; line++) {
        G_menu_lines[line][0U] = '\0';
    }
    return ERR_OK;
}

static int set_line(uint8_t line, const char *text)
{
    uint8_t column = 0U;

    if (text == NULL) return ERR_PARAM;
    if (line >= APP_MENU_LINE_COUNT) return ERR_RANGE;
    while ((text[column] != '\0') &&
           (column < APP_MENU_LINE_CHARACTERS)) {
        G_menu_lines[line][column] = text[column];
        column++;
    }
    G_menu_lines[line][column] = '\0';
    return ERR_OK;
}

static int format_unsigned_3(uint16_t value, char output[4])
{
    int8_t index;

    if (output == NULL) return ERR_PARAM;
    if (value > 999U) return ERR_RANGE;
    for (index = 2; index >= 0; index--) {
        output[index] = (char)('0' + (value % 10U));
        value /= 10U;
    }
    output[3] = '\0';
    return ERR_OK;
}

static int format_signed_1(float value, char output[8])
{
    float magnitude;
    uint32_t scaled;

    if (output == NULL) return ERR_PARAM;
    magnitude = (value < 0.0f) ? -value : value;
    if ((value != value) || (magnitude > 999.9f)) return ERR_RANGE;
    scaled = (uint32_t)((magnitude * 10.0f) + 0.5f);
    output[0] = (value < 0.0f) ? '-' : '+';
    output[1] = (char)('0' + ((scaled / 1000U) % 10U));
    output[2] = (char)('0' + ((scaled / 100U) % 10U));
    output[3] = (char)('0' + ((scaled / 10U) % 10U));
    output[4] = '.';
    output[5] = (char)('0' + (scaled % 10U));
    output[6] = '\0';
    return ERR_OK;
}

static int set_fixed_line(uint8_t line, const char *label, float value)
{
    char formatted[8];
    uint8_t column = 0U;
    uint8_t index = 0U;
    int ret;

    if (label == NULL) return ERR_PARAM;
    if (line >= APP_MENU_LINE_COUNT) return ERR_RANGE;
    ret = format_signed_1(value, formatted);
    if (ret != ERR_OK) return ret;
    while ((label[index] != '\0') &&
           (column < APP_MENU_LINE_CHARACTERS)) {
        G_menu_lines[line][column++] = label[index++];
    }
    index = 0U;
    while ((formatted[index] != '\0') &&
           (column < APP_MENU_LINE_CHARACTERS)) {
        G_menu_lines[line][column++] = formatted[index++];
    }
    G_menu_lines[line][column] = '\0';
    return ERR_OK;
}

static int set_sample_line(uint16_t sample_count)
{
    char formatted[4];
    int ret = set_line(4U, "SAMPLES ");

    if (ret != ERR_OK) return ret;
    if (sample_count > LINE_SENSOR_CALIBRATION_SAMPLE_COUNT) {
        sample_count = LINE_SENSOR_CALIBRATION_SAMPLE_COUNT;
    }
    ret = format_unsigned_3(sample_count, formatted);
    if (ret != ERR_OK) return ret;
    G_menu_lines[4U][8U] = formatted[0];
    G_menu_lines[4U][9U] = formatted[1];
    G_menu_lines[4U][10U] = formatted[2];
    G_menu_lines[4U][11U] = '/';
    ret = format_unsigned_3(LINE_SENSOR_CALIBRATION_SAMPLE_COUNT, formatted);
    if (ret != ERR_OK) return ret;
    G_menu_lines[4U][12U] = formatted[0];
    G_menu_lines[4U][13U] = formatted[1];
    G_menu_lines[4U][14U] = formatted[2];
    G_menu_lines[4U][15U] = '\0';
    return ERR_OK;
}

static int render_modules(void)
{
    int ret = set_line(0U, "MODULE CAL/INIT");

    if (ret != ERR_OK) return ret;
    ret = set_line(2U, (G_menu_module_selection == 0U) ?
                   "> LINE CALIBRATION" : "  LINE CALIBRATION");
    if (ret != ERR_OK) return ret;
    ret = set_line(3U, (G_menu_module_selection == 1U) ?
                   "> IMU ATTITUDE" : "  IMU ATTITUDE");
    if (ret == ERR_OK) ret = set_line(6U, "OK:ENTER  BACK");
    return ret;
}

static int render_line_calibration(void)
{
    LineSensor_CalibrationState_t state;
    uint16_t sample_count;
    int ret = LineSensor_GetCalibrationState(&state, &sample_count);

    if (ret != ERR_OK) return ret;
    ret = set_line(0U, "LINE CALIBRATION");
    if (ret != ERR_OK) return ret;
    if (state == LINE_SENSOR_CAL_STATE_COLLECTING_BACKGROUND) {
        ret = set_line(2U, "CAPTURE WHITE...");
        if (ret == ERR_OK) ret = set_sample_line(sample_count);
    } else if (state == LINE_SENSOR_CAL_STATE_BACKGROUND_READY) {
        ret = set_line(2U, "PLACE ON BLACK LINE");
        if (ret == ERR_OK) ret = set_line(4U, "OK: CAPTURE LINE");
    } else if (state == LINE_SENSOR_CAL_STATE_COLLECTING_LINE) {
        ret = set_line(2U, "CAPTURE LINE...");
        if (ret == ERR_OK) ret = set_sample_line(sample_count);
    } else if ((state == LINE_SENSOR_CAL_STATE_READY) ||
               (state == LINE_SENSOR_CAL_STATE_LINE_READY)) {
        ret = set_line(2U, "CALIBRATION READY");
        if (ret == ERR_OK) ret = set_line(4U, "OK: RESTART");
    } else if (state == LINE_SENSOR_CAL_STATE_FAULT) {
        ret = set_line(2U, "CALIBRATION FAULT");
        if (ret == ERR_OK) ret = set_line(4U, "OK: RETRY WHITE");
    } else {
        ret = set_line(2U, "PLACE ON WHITE");
        if (ret == ERR_OK) ret = set_line(4U, "OK: CAPTURE WHITE");
    }
    if (ret == ERR_OK) ret = set_line(7U, "BACK: MODULE MENU");
    return ret;
}

static int render_imu_calibrating(const Attitude_Status_t *status)
{
    char percent[4];
    uint16_t progress;
    int ret;

    if (status == NULL) return ERR_PARAM;
    progress = (uint16_t)((status->calibration_progress * 100.0f) + 0.5f);
    if (progress > 100U) progress = 100U;
    ret = format_unsigned_3(progress, percent);
    if (ret != ERR_OK) return ret;
    ret = set_line(2U, "CALIBRATING");
    if (ret != ERR_OK) return ret;
    G_menu_lines[2U][11U] = ' ';
    G_menu_lines[2U][12U] = percent[0];
    G_menu_lines[2U][13U] = percent[1];
    G_menu_lines[2U][14U] = percent[2];
    G_menu_lines[2U][15U] = '%';
    G_menu_lines[2U][16U] = '\0';
    return set_line(4U, "KEEP VEHICLE STILL");
}

static int render_imu_attitude(void)
{
    Attitude_Status_t status;
    Attitude_Euler_t euler;
    int ret = Attitude_GetStatus(&status);

    if (ret != ERR_OK) return ret;
    ret = set_line(0U, "IMU ATTITUDE");
    if (ret != ERR_OK) return ret;
    if (!status.ready) {
        ret = render_imu_calibrating(&status);
    } else {
        ret = Attitude_GetEuler(&euler);
        if (ret == ERR_BUSY) return render_imu_calibrating(&status);
        if (ret != ERR_OK) return ret;
        ret = set_fixed_line(2U, "ROLL  ", euler.roll_deg);
        if (ret == ERR_OK) ret = set_fixed_line(3U, "PITCH ", euler.pitch_deg);
        if (ret == ERR_OK) ret = set_fixed_line(4U, "YAW   ", euler.yaw_deg);
        if (ret == ERR_OK) {
            ret = set_line(6U, status.stationary ? "STATE: STATIONARY" :
                           "STATE: MOVING");
        }
    }
    if (ret == ERR_OK) ret = set_line(7U, "BACK: MODULE MENU");
    return ret;
}

static int start_line_capture(void)
{
    LineSensor_CalibrationState_t state;
    uint16_t sample_count;
    int ret = LineSensor_GetCalibrationState(&state, &sample_count);

    if (ret != ERR_OK) return ret;
    (void)sample_count;
    if (state == LINE_SENSOR_CAL_STATE_BACKGROUND_READY) {
        return LineSensor_StartCalibration(LINE_SENSOR_CALIBRATION_LINE);
    }
    if ((state == LINE_SENSOR_CAL_STATE_COLLECTING_BACKGROUND) ||
        (state == LINE_SENSOR_CAL_STATE_COLLECTING_LINE)) return ERR_OK;
    return LineSensor_StartCalibration(LINE_SENSOR_CALIBRATION_BACKGROUND);
}

static int handle_modules_event(Button_Event_t event)
{
    if ((event == BUTTON_EVENT_UP) || (event == BUTTON_EVENT_DOWN)) {
        G_menu_module_selection =
            (uint8_t)((G_menu_module_selection + 1U) %
                      APP_MENU_MODULE_ITEM_COUNT);
    } else if (event == BUTTON_EVENT_CONFIRM) {
        G_menu_view = (G_menu_module_selection == 0U) ?
            APP_MENU_VIEW_LINE_CALIBRATION : APP_MENU_VIEW_IMU_ATTITUDE;
    } else if (event == BUTTON_EVENT_BACK) {
        G_menu_view = APP_MENU_VIEW_ROOT;
    }
    return ERR_OK;
}

static int handle_vehicle_test_event(Button_Event_t event)
{
    AppVehicleTest_Status_t status;
    int ret = AppVehicleTest_GetStatus(&status);

    if (ret != ERR_OK) return ret;
    if ((event == BUTTON_EVENT_BACK) && status.active) {
        return AppVehicleTest_Abort();
    }
    if (event == BUTTON_EVENT_BACK) {
        G_menu_view = APP_MENU_VIEW_ROOT;
        return ERR_OK;
    }
    if ((event == BUTTON_EVENT_UP) && (!status.active)) {
        return AppVehicleTest_Start();
    }
    return ERR_OK;
}

static int handle_event(Button_Event_t event)
{
    int ret = ERR_OK;

    if ((event <= BUTTON_EVENT_NONE) || (event > BUTTON_EVENT_BACK)) {
        return ERR_RANGE;
    }
    if (G_menu_view == APP_MENU_VIEW_ROOT) {
        if (event == BUTTON_EVENT_UP) {
            ret = AppVehicleTest_Start();
            if (ret == ERR_OK) G_menu_view = APP_MENU_VIEW_VEHICLE_TEST;
        } else if (event == BUTTON_EVENT_CONFIRM) {
            G_menu_view = APP_MENU_VIEW_MODULES;
        }
    } else if (G_menu_view == APP_MENU_VIEW_VEHICLE_TEST) {
        ret = handle_vehicle_test_event(event);
    } else if (G_menu_view == APP_MENU_VIEW_MODULES) {
        ret = handle_modules_event(event);
    } else if (G_menu_view == APP_MENU_VIEW_LINE_CALIBRATION) {
        if (event == BUTTON_EVENT_BACK) G_menu_view = APP_MENU_VIEW_MODULES;
        else if (event == BUTTON_EVENT_CONFIRM) ret = start_line_capture();
    } else if (G_menu_view == APP_MENU_VIEW_IMU_ATTITUDE) {
        if (event == BUTTON_EVENT_BACK) G_menu_view = APP_MENU_VIEW_MODULES;
    } else {
        return ERR_FAULT;
    }
    if (ret == ERR_OK) G_menu_page_dirty = true;
    return ret;
}

static int show_text_page(const Oled_TextPage_t *page)
{
    if (page == NULL) return ERR_PARAM;
#ifdef INCLUDE_TESTS
    if (G_menu_test_oled_override) {
        G_menu_test_oled_calls++;
        return G_menu_test_oled_result;
    }
#endif
    return Oled_ShowTextPage(page);
}

static int copy_page(const Oled_TextPage_t *source, Oled_TextPage_t *page)
{
    uint8_t line;
    int ret;

    if ((source == NULL) || (page == NULL)) return ERR_PARAM;
    ret = clear_page();
    for (line = 0U; (line < APP_MENU_LINE_COUNT) && (ret == ERR_OK); line++) {
        ret = set_line(line, source->line[line]);
        page->line[line] = G_menu_lines[line];
    }
    return ret;
}

static int render_current_page(void)
{
    Oled_TextPage_t source;
    Oled_TextPage_t page;
    uint8_t line;
    int ret;

    if (G_menu_view == APP_MENU_VIEW_ROOT) {
        ret = AppStatusView_BuildOverview(&source);
        if (ret == ERR_OK) ret = copy_page(&source, &page);
    } else if (G_menu_view == APP_MENU_VIEW_VEHICLE_TEST) {
        ret = AppStatusView_BuildVehicleTest(&source);
        if (ret == ERR_OK) ret = copy_page(&source, &page);
    } else {
        ret = clear_page();
        if ((ret == ERR_OK) && (G_menu_view == APP_MENU_VIEW_MODULES)) {
            ret = render_modules();
        } else if ((ret == ERR_OK) &&
                   (G_menu_view == APP_MENU_VIEW_LINE_CALIBRATION)) {
            ret = render_line_calibration();
        } else if ((ret == ERR_OK) &&
                   (G_menu_view == APP_MENU_VIEW_IMU_ATTITUDE)) {
            ret = render_imu_attitude();
        } else if (ret == ERR_OK) {
            ret = ERR_FAULT;
        }
        for (line = 0U; line < APP_MENU_LINE_COUNT; line++) {
            page.line[line] = G_menu_lines[line];
        }
    }
    if (ret != ERR_OK) return ret;
    return show_text_page(&page);
}

int AppMenu_Init(void)
{
    if (G_menu_initialized) return ERR_BUSY;
    G_menu_view = APP_MENU_VIEW_ROOT;
    G_menu_module_selection = 0U;
    G_menu_page_dirty = true;
#ifdef INCLUDE_TESTS
    G_menu_test_oled_override = false;
    G_menu_test_oled_result = ERR_OK;
    G_menu_test_oled_calls = 0U;
#endif
    G_menu_initialized = true;
    return ERR_OK;
}

int AppMenu_DeInit(void)
{
    if (!G_menu_initialized) return ERR_NOT_INIT;
    G_menu_page_dirty = false;
#ifdef INCLUDE_TESTS
    G_menu_test_oled_override = false;
#endif
    G_menu_initialized = false;
    return ERR_OK;
}

int AppMenu_SelfTest(void)
{
    if (!G_menu_initialized) return ERR_NOT_INIT;
    return Button_SelfTest();
}

int AppMenu_Service(void)
{
    Button_Event_t event;
    bool periodic_refresh;
    int ret;

    if (!G_menu_initialized) return ERR_NOT_INIT;
    ret = Button_GetEvent(&event);
    if (ret == ERR_OK) {
        ret = handle_event(event);
        if (ret != ERR_OK) return ret;
    } else if (ret != ERR_BUSY) {
        return ret;
    }
    periodic_refresh = (G_menu_view == APP_MENU_VIEW_ROOT) ||
        (G_menu_view == APP_MENU_VIEW_VEHICLE_TEST) ||
        (G_menu_view == APP_MENU_VIEW_LINE_CALIBRATION) ||
        (G_menu_view == APP_MENU_VIEW_IMU_ATTITUDE);
    /* Static pages render only after state changes to stay within task budget. */
    if ((!G_menu_page_dirty) && (!periodic_refresh)) return ERR_OK;
    ret = render_current_page();
    if (ret == ERR_BUSY) return ERR_OK;
    if (ret != ERR_OK) return ret;
    G_menu_page_dirty = false;
    return ERR_OK;
}

#ifdef INCLUDE_TESTS
int AppMenu_TestSetOledResult(int result)
{
    if (!G_menu_initialized) return ERR_NOT_INIT;
    G_menu_test_oled_result = result;
    G_menu_test_oled_override = true;
    return ERR_OK;
}

int AppMenu_TestGetOledCallCount(uint32_t *call_count)
{
    if (call_count == NULL) return ERR_PARAM;
    if (!G_menu_initialized) return ERR_NOT_INIT;
    *call_count = G_menu_test_oled_calls;
    return ERR_OK;
}

int AppMenu_TestGetLine(uint8_t line, const char **text)
{
    if (text == NULL) return ERR_PARAM;
    if (line >= APP_MENU_LINE_COUNT) return ERR_RANGE;
    if (!G_menu_initialized) return ERR_NOT_INIT;
    *text = G_menu_lines[line];
    return ERR_OK;
}
#endif
