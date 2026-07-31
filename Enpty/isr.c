/**
 * @file  isr.c
 * @brief Central interrupt entry points
 */

#include "BSP/bsp_i2c.h"
#include "BSP/bsp_can.h"
#include "BSP/bsp_line_sensor.h"
#include "BSP/bsp_uart.h"
#include "ti_msp_dl_config.h"

void OLEDI2C_INST_IRQHandler(void)
{
    BSP_I2C_IRQHandler();
}

void CAN0_INST_IRQHandler(void)
{
    BSP_CAN_IRQHandler();
}

void LINE_SENSOR_ADC_INST_IRQHandler(void)
{
    BSP_LineSensor_IRQHandler();
}

void VOFA_INST_IRQHandler(void)
{
    BSP_UART_IRQHandler();
}
