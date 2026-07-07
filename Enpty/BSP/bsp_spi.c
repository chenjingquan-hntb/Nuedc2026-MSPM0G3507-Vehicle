/**
 * @file    bsp_spi.c
 * @brief   SPI 板级支持包实现
 * @version 1.0
 * @date    2026-07-07
 *
 * @硬件资源: SPI1 (PB7=MISO, PB8=MOSI, PB9=SCLK)
 *           GPIO PB6=CS1_A (加速度计), PB27=CS2_G (陀螺仪)
 * @SPI配置:  Controller Mode 0, 8 MHz, 8-bit data, MSB first
 */

#include "bsp_spi.h"
#include "Config/config_board.h"
#include "Config/config_errors.h"

#include "ti_msp_dl_config.h"

/* ---- 模块状态 ---- */
static bool g_spi_initialized = false;

/* ---- HAL 工具 ---- */

void BSP_Delay_cycles(uint32_t cycles)
{
    delay_cycles(cycles);
}

/* ---- 内部 CS 控制 ---- */

static int cs_accel_enable(void)
{
    DL_GPIO_clearPins(BMI088_CS_ACCEL_PORT, BMI088_CS_ACCEL_PIN);
    return ERR_OK;
}

static int cs_accel_disable(void)
{
    DL_GPIO_setPins(BMI088_CS_ACCEL_PORT, BMI088_CS_ACCEL_PIN);
    return ERR_OK;
}

static int cs_gyro_enable(void)
{
    DL_GPIO_clearPins(BMI088_CS_GYRO_PORT, BMI088_CS_GYRO_PIN);
    return ERR_OK;
}

static int cs_gyro_disable(void)
{
    DL_GPIO_setPins(BMI088_CS_GYRO_PORT, BMI088_CS_GYRO_PIN);
    return ERR_OK;
}

/* ================================================================
 *  API 实现
 * ================================================================ */

int BSP_SPI_Init(void)
{
    cs_accel_disable();
    cs_gyro_disable();

    g_spi_initialized = true;
    return ERR_OK;
}

int BSP_SPI_DeInit(void)
{
    cs_accel_disable();
    cs_gyro_disable();

    DL_SPI_disable(BMI088SPI_INST);
    g_spi_initialized = false;
    return ERR_OK;
}

int BSP_SPI_SelfTest(void)
{
    cs_accel_disable();
    cs_gyro_disable();

    cs_accel_enable();
    BSP_Delay_cycles(1000);
    cs_accel_disable();

    cs_gyro_enable();
    BSP_Delay_cycles(1000);
    cs_gyro_disable();

    return ERR_OK;
}

/* ---- 片选接口 ---- */

int BSP_SPI_CS_Accel_Enable(void)
{
    return cs_accel_enable();
}

int BSP_SPI_CS_Accel_Disable(void)
{
    return cs_accel_disable();
}

int BSP_SPI_CS_Gyro_Enable(void)
{
    return cs_gyro_enable();
}

int BSP_SPI_CS_Gyro_Disable(void)
{
    return cs_gyro_disable();
}

/* ---- 数据传输 ---- */

int BSP_SPI_Transfer(uint8_t tx_data, uint8_t *rx_data)
{
    if (!g_spi_initialized) {
        return ERR_NOT_INIT;
    }

    DL_SPI_transmitDataBlocking8(BMI088SPI_INST, tx_data);
    uint8_t rx = DL_SPI_receiveDataBlocking8(BMI088SPI_INST);

    if (rx_data != NULL) {
        *rx_data = rx;
    }

    return ERR_OK;
}

int BSP_SPI_WriteBurst(const uint8_t *buf, uint8_t len)
{
    if (buf == NULL || len == 0) {
        return ERR_PARAM;
    }
    if (!g_spi_initialized) {
        return ERR_NOT_INIT;
    }

    for (uint8_t i = 0; i < len; i++) {
        DL_SPI_transmitDataBlocking8(BMI088SPI_INST, buf[i]);
        (void)DL_SPI_receiveDataBlocking8(BMI088SPI_INST);
    }

    return ERR_OK;
}

int BSP_SPI_ReadBurst(uint8_t *buf, uint8_t len)
{
    if (buf == NULL || len == 0) {
        return ERR_PARAM;
    }
    if (!g_spi_initialized) {
        return ERR_NOT_INIT;
    }

    for (uint8_t i = 0; i < len; i++) {
        DL_SPI_transmitDataBlocking8(BMI088SPI_INST, 0xFF);
        buf[i] = DL_SPI_receiveDataBlocking8(BMI088SPI_INST);
    }

    return ERR_OK;
}
