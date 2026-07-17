/**
 * @file  isr.c
 * @brief Central interrupt entry points
 */

#include "BSP/bsp_i2c.h"
#include "BSP/bsp_can.h"
#include "BSP/bsp_line_sensor.h"
#include "BSP/bsp_maixcam_uart.h"
#include "BSP/bsp_spi.h"
#include "BSP/bsp_uart.h"
#include "System/sys_tick.h"
#include "ti_msp_dl_config.h"

void TIMG12_IRQHandler(void)
{
    AppTick_IRQHandler();
}

void DEBUG_UART_INST_IRQHandler(void)
{
    BSP_UART_IRQHandler();
}

void MAIXCAM_UART_INST_IRQHandler(void)
{
    BSP_MaixcamUART_IRQHandler();
}

void BMI088SPI_INST_IRQHandler(void)
{
    BSP_SPI_IRQHandler();
}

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
