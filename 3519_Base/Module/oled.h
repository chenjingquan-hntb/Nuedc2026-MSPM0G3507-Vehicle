/**
 * @file    oled.h
 * @brief   SSD1315 128x64 OLED display module
 * @version 1.0
 * @date    2026-07-13
 *
 * @dependency BSP (bsp_i2c)
 * @used_by App
 * @hardware SSD1315 I2C OLED at address 0x3C
 *
 * @note    Oled_Service() must run at OLED_SERVICE_PERIOD_MS.
 * @warning Initialization and refresh are asynchronous.
 */

#ifndef OLED_H
#define OLED_H

#include <stdint.h>

#define OLED_LINE_CHANNEL_COUNT  8U
#define OLED_TEXT_PAGE_LINE_COUNT 8U

typedef struct {
    float accel_x_mg;
    float accel_y_mg;
    float accel_z_mg;
    float gyro_x_dps;
    float gyro_y_dps;
    float gyro_z_dps;
} Oled_ImuData_t;

typedef enum {
    OLED_LINE_STATUS_CALIBRATION_INVALID = 0,
    OLED_LINE_STATUS_VALID,
    OLED_LINE_STATUS_LOST,
    OLED_LINE_STATUS_WIDE_LINE,
    OLED_LINE_STATUS_STALE,
    OLED_LINE_STATUS_HARDWARE_FAULT,
} Oled_LineStatus_t;

typedef struct {
    float gyro_x_dps;
    float gyro_y_dps;
    float gyro_z_dps;
    uint16_t line_raw[OLED_LINE_CHANNEL_COUNT];
    uint32_t line_sequence;
    int16_t line_position_0p1_mm;
    uint8_t line_mask;
    Oled_LineStatus_t line_status;
} Oled_SensorData_t;

typedef struct {
    const char *line[OLED_TEXT_PAGE_LINE_COUNT];
} Oled_TextPage_t;

/**
 * @brief   Initialize OLED state and schedule the power-up sequence.
 * @retval  ERR_OK: initialization scheduled
 * @retval  ERR_BUSY: module was already initialized
 * @retval  Other: BSP state error
 */
int Oled_Init(void);

/**
 * @brief   Stop OLED activity and release module state.
 * @retval  ERR_OK: deinitialized
 * @retval  ERR_NOT_INIT: module was not initialized
 */
int Oled_DeInit(void);

/**
 * @brief   Report whether the SSD1315 initialization was acknowledged.
 * @retval  ERR_OK: display initialization completed
 * @retval  ERR_BUSY: controller initialization is active
 * @retval  ERR_NOT_INIT: module was not initialized
 * @retval  Other: last I2C error
 */
int Oled_SelfTest(void);

/**
 * @brief   Render BMI088 unfiltered measurements and request a refresh.
 * @param   data: six-axis values in mg and dps
 * @retval  ERR_OK: frame accepted
 * @retval  ERR_PARAM: data is NULL
 * @retval  ERR_NOT_INIT: module was not initialized
 * @retval  ERR_BUSY: initialization or previous refresh is active
 * @retval  Other: last I2C error
 */
int Oled_ShowImuRaw(const Oled_ImuData_t *data);

/**
 * @brief   Render gyro and 8-channel line data and request a refresh.
 * @param   data: stable App-composed sensor snapshot
 * @retval  ERR_OK: frame accepted
 * @retval  ERR_PARAM: data is NULL
 * @retval  ERR_RANGE: raw data or status is invalid
 * @retval  ERR_NOT_INIT: module was not initialized
 * @retval  ERR_BUSY: initialization or previous refresh is active
 * @retval  Other: last I2C error
 */
int Oled_ShowSensorData(const Oled_SensorData_t *data);

/**
 * @brief   Render eight App-composed diagnostic text lines.
 * @param   page: line pointers copied synchronously into the frame buffer
 * @retval  ERR_OK: frame accepted
 * @retval  ERR_PARAM: page or any line is NULL
 * @retval  ERR_NOT_INIT: module was not initialized
 * @retval  ERR_BUSY: initialization or previous refresh is active
 */
int Oled_ShowTextPage(const Oled_TextPage_t *page);

/**
 * @brief   Advance one non-blocking initialization or refresh step.
 * @retval  ERR_OK: service step completed
 * @retval  ERR_NOT_INIT: module was not initialized
 * @retval  ERR_TIMEOUT: an I2C transaction exceeded its deadline
 * @retval  ERR_NACK: display did not acknowledge
 * @retval  ERR_FAULT: controller fault
 */
int Oled_Service(void);

#ifdef INCLUDE_TESTS
/** @brief Render a sensor frame without starting I2C, for deterministic tests. */
int Oled_TestRenderSensorData(const Oled_SensorData_t *data);
#endif

#endif /* OLED_H */
