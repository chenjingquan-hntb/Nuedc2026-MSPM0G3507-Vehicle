/**
 * @file    line_sensor_processing.h
 * @brief   Private normalized-error and filter processing for line_sensor
 * @version 1.0
 * @date    2026-07-24
 */

#ifndef LINE_SENSOR_PROCESSING_H
#define LINE_SENSOR_PROCESSING_H

#include <stdint.h>

#include "line_sensor.h"

int LineSensorProcessing_Init(void);
int LineSensorProcessing_Reset(void);
int LineSensorProcessing_Calculate(
    const uint16_t raw[LINE_SENSOR_CHANNEL_COUNT],
    const LineSensor_Calibration_t *calibration, LineSensor_Data_t *data);

#endif /* LINE_SENSOR_PROCESSING_H */
