/**
 * @file  isr.c
 * @brief Central interrupt entry points
 */

#include "BSP/bsp_line_sensor.h"
#include "ti_msp_dl_config.h"

void LINE_SENSOR_ADC_INST_IRQHandler(void)
{
    BSP_LineSensor_IRQHandler();
}
