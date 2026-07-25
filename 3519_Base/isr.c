/**
 * @file    isr.c
 * @brief   Central interrupt entry points for 3519_Base
 * @version 1.0
 * @date    2026-07-22
 */

#include "BSP/bsp_can.h"
#include "BSP/bsp_encoder.h"
#include "BSP/bsp_i2c.h"
#include "BSP/bsp_line_sensor.h"
#include "BSP/bsp_maixcam_uart.h"
#include "BSP/bsp_spi.h"
#include "BSP/bsp_uart.h"
#include "System/sys_event.h"
#include "System/sys_tick.h"
#include "ti_msp_dl_config.h"

/* ---- System tick (1ms, TIMG12) ---- */
void TIMG12_IRQHandler(void)
{
    AppTick_IRQHandler();
}

/* ---- DEBUG UART (UART0) ---- */
void DEBUG_UART_INST_IRQHandler(void)
{
    BSP_UART_IRQHandler();
}

/* ---- MaixCAM UART (UART1) ---- */
void MAIXCAM_UART_INST_IRQHandler(void)
{
    BSP_MaixcamUART_IRQHandler();
}

/* ---- BMI088 SPI ---- */
void BMI088SPI_INST_IRQHandler(void)
{
    BSP_SPI_IRQHandler();
}

/* ---- SSD1315 OLED I2C ---- */
void OLEDI2C_INST_IRQHandler(void)
{
    BSP_I2C_IRQHandler();
}

/* ---- CAN0 (MCAN) ---- */
void CAN0_INST_IRQHandler(void)
{
    BSP_CAN_IRQHandler();
}

/* ---- Right wheel encoder capture (TIMG7) ---- */
void ENCODER2_CAPTURE_INST_IRQHandler(void)
{
    BSP_Encoder_IRQHandler();
}

/* ---- Line sensor ADC12 ---- */
void LINE_SENSOR_ADC_INST_IRQHandler(void)
{
    BSP_LineSensor_IRQHandler();
}
