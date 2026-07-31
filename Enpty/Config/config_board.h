/**
 * @file    config_board.h
 * @brief   板级硬件定义 — 引脚映射、SPI 参数、BMI088 量程
 * @version 1.0
 * @date    2026-07-07
 *
 * @note    天猛星开发板 (MSPM0G3507)
 * @warning 禁止在此文件中直接定义外设实例名 — 由 SysConfig 管理
 */

#ifndef CONFIG_BOARD_H
#define CONFIG_BOARD_H

/* ---- MSPM0 硬件常量 (来自 MSPM0G3507 数据手册) ---- */
#include <ti/devices/msp/msp.h>

/* ================================================================
 *  BMI088 片选引脚 (GPIOB, 软件控制)
 * ================================================================ */

/** 加速度计 CS — PB6 (SPI1 CS1_A) */
#define BMI088_CS_ACCEL_PORT       GPIOB
#define BMI088_CS_ACCEL_PIN        DL_GPIO_PIN_6

/** 陀螺仪 CS — PB27 (SPI1 CS2_G) */
#define BMI088_CS_GYRO_PORT        GPIOB
#define BMI088_CS_GYRO_PIN         DL_GPIO_PIN_27

/* ================================================================
 *  BMI088 默认配置参数
 * ================================================================ */

/** Accelerometer range: 0x01 = +/-6g. */
#define BMI088_ACCEL_RANGE         0x01

/** Accelerometer config: 0xAA = 400Hz ODR, normal bandwidth. */
#define BMI088_ACCEL_CONF          0xAA

/** 陀螺仪量程: 0x00 = ±2000 °/s */
#define BMI088_GYRO_RANGE          0x00

/** 陀螺仪带宽: 0x00 = 2000Hz ODR, 532Hz BW */
#define BMI088_GYRO_BANDWIDTH      0x00

/* ================================================================
 *  SSD1315 OLED hardware configuration
 * ================================================================ */

/** 7-bit I2C address selected by the module SA0 strap. */
#define OLED_I2C_ADDRESS           0x3CU

#endif /* CONFIG_BOARD_H */
