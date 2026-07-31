/**
 * @file    imu.c
 * @brief   BMI088 六轴 IMU SPI 驱动实现
 * @version 1.0
 * @date    2026-07-07
 *
 * @初始化顺序:
 *   1. Dummy SPI 读 → 加速度计 I2C→SPI 模式切换
 *   2. 验证 ACC_CHIP_ID (0x1E) + GYRO_CHIP_ID (0x0F)
 *   3. 加速度计: PWR_CONF=0x00 → PWR_CTRL=0x04 → 等 5ms
 *   4. 配置加速度计量程 + ODR
 *   5. 配置陀螺仪量程 + 带宽
 */

#include <stddef.h>

#include "imu.h"
#include "BSP/bsp_spi.h"
#include "Config/config_board.h"
#include "Config/config_errors.h"

/* ================================================================
 *  寄存器地址宏
 * ================================================================ */

/* 加速度计寄存器 */
#define ACC_REG_CHIP_ID      0x00
#define ACC_REG_STATUS       0x03
#define ACC_REG_DATA         0x12
#define ACC_REG_TEMP_MSB     0x22
#define ACC_REG_TEMP_LSB     0x23
#define ACC_REG_CONF         0x40
#define ACC_REG_RANGE        0x41
#define ACC_REG_PWR_CONF     0x7C
#define ACC_REG_PWR_CTRL     0x7D

/* 陀螺仪寄存器 */
#define GYRO_REG_CHIP_ID     0x00
#define GYRO_REG_DATA        0x02
#define GYRO_REG_RANGE       0x0F
#define GYRO_REG_BANDWIDTH   0x10
#define GYRO_REG_LPM1        0x11

/* 寄存器常量 */
#define ACC_CHIP_ID_EXPECTED   0x1E
#define GYRO_CHIP_ID_EXPECTED  0x0F
#define ACC_PWR_ACTIVE         0x00
#define ACC_PWR_ON             0x04
#define ACC_STATUS_DATA_READY   0x80
#define GYRO_LPM1_SUSPEND      0x80

/* 温度传感器: 11-bit 有符号, 0.125°C/LSB, 偏移 23°C, 更新周期 ~1.28s */
#define TEMP_11BIT_MAX      1023   /* (1 << 10) - 1 */
#define TEMP_11BIT_RANGE    2048   /* 1 << 11 */
#define TEMP_SCALE_C         0.125f
#define TEMP_OFFSET_C       23.0f

/* ---- 写操作间隔 (正常模式 ≥ 2us) ---- */
#define WRITE_DELAY_CYCLES  160    /* 2us @ 80MHz */

/* ================================================================
 *  模块状态
 * ================================================================ */

static Imu_Mode_t g_imu_mode = IMU_MODE_OFF;
static uint8_t g_accel_range_id = BMI088_ACCEL_RANGE;
static uint8_t g_gyro_range_id  = BMI088_GYRO_RANGE;

/* ---- 转换系数表 (flash, .rodata) ---- */
static const float k_accel_scale[] = {
    [IMU_ACCEL_RANGE_3G]  = 0.0916f,
    [IMU_ACCEL_RANGE_6G]  = 0.183f,
    [IMU_ACCEL_RANGE_12G] = 0.366f,
    [IMU_ACCEL_RANGE_24G] = 0.732f,
};

static const float k_gyro_scale[] = {
    [IMU_GYRO_RANGE_2000] = 2000.0f / 32768.0f,
    [IMU_GYRO_RANGE_1000] = 1000.0f / 32768.0f,
    [IMU_GYRO_RANGE_500]  = 500.0f  / 32768.0f,
    [IMU_GYRO_RANGE_250]  = 250.0f  / 32768.0f,
    [IMU_GYRO_RANGE_125]  = 125.0f  / 32768.0f,
};

/* ================================================================
 *  内部辅助函数
 * ================================================================ */

static int accel_write_reg(uint8_t reg, uint8_t data)
{
    int ret;
    uint8_t buf[2] = { reg, data };

    ret = BSP_SPI_CS_Accel_Enable();
    if (ret != ERR_OK) return ret;

    ret = BSP_SPI_WriteBurst(buf, 2);
    BSP_SPI_CS_Accel_Disable();

    if (ret == ERR_OK) {
        BSP_Delay_cycles(WRITE_DELAY_CYCLES);
    }
    return ret;
}

/**
 * @brief   单字节读加速度计寄存器
 * @note    加速度计协议: 发 1 byte cmd + 2 byte 读 → 丢弃前 2 个接收字节
 *          第 3 字节才是有效数据。此 dummy byte 是加速度计 SPI 协议固有特征
 */
static int accel_read_reg(uint8_t reg, uint8_t *value)
{
    int ret;

    if (value == NULL) return ERR_PARAM;

    ret = BSP_SPI_CS_Accel_Enable();
    if (ret != ERR_OK) return ret;

    BSP_SPI_Transfer(0x80 | reg, NULL);
    BSP_SPI_Transfer(0xFF, NULL);
    BSP_SPI_Transfer(0xFF, value);

    BSP_SPI_CS_Accel_Disable();
    return ERR_OK;
}

static int gyro_write_reg(uint8_t reg, uint8_t data)
{
    int ret;
    uint8_t buf[2] = { reg, data };

    ret = BSP_SPI_CS_Gyro_Enable();
    if (ret != ERR_OK) return ret;

    ret = BSP_SPI_WriteBurst(buf, 2);
    BSP_SPI_CS_Gyro_Disable();

    if (ret == ERR_OK) {
        BSP_Delay_cycles(WRITE_DELAY_CYCLES);
    }
    return ret;
}

/**
 * @brief   单字节读陀螺仪寄存器 (标准 SPI，无 dummy byte)
 */
static int gyro_read_reg(uint8_t reg, uint8_t *value)
{
    int ret;

    if (value == NULL) return ERR_PARAM;

    ret = BSP_SPI_CS_Gyro_Enable();
    if (ret != ERR_OK) return ret;

    BSP_SPI_Transfer(0x80 | reg, NULL);
    BSP_SPI_Transfer(0xFF, value);

    BSP_SPI_CS_Gyro_Disable();
    return ERR_OK;
}

/**
 * @brief   6 字节原始数据 → float 向量 (通用转换)
 * @param   raw:  6 字节 {X_LSB, X_MSB, Y_LSB, Y_MSB, Z_LSB, Z_MSB}
 * @param   scale_table: 量程转换系数表
 * @param   range_id:    当前量程 ID (查表索引)
 * @param   out:   [out] 转换结果
 */
static int convert_raw(const uint8_t raw[6], const float scale_table[],
                       uint8_t range_id, Imu_Vec3_t *out)
{
    if (out == NULL) return ERR_PARAM;

    int16_t rx = (int16_t)((raw[1] << 8) | raw[0]);
    int16_t ry = (int16_t)((raw[3] << 8) | raw[2]);
    int16_t rz = (int16_t)((raw[5] << 8) | raw[4]);

    float s = scale_table[range_id];
    out->x = (float)rx * s;
    out->y = (float)ry * s;
    out->z = (float)rz * s;

    return ERR_OK;
}

/* ================================================================
 *  生命周期 API
 * ================================================================ */

static int accel_init_common(void)
{
    uint8_t id;
    int ret;

    BSP_SPI_CS_Accel_Disable();
    BSP_SPI_CS_Gyro_Disable();

    /* A CS rising edge after the dummy read switches the accel die to SPI. */
    ret = BSP_SPI_CS_Accel_Enable();
    if (ret != ERR_OK) return ret;
    (void)BSP_SPI_Transfer(0x80U | ACC_REG_CHIP_ID, NULL);
    (void)BSP_SPI_Transfer(0xFFU, NULL);
    (void)BSP_SPI_CS_Accel_Disable();
    BSP_Delay_cycles(80000U);

    ret = accel_read_reg(ACC_REG_CHIP_ID, &id);
    if (ret != ERR_OK) return ret;
    if (id != ACC_CHIP_ID_EXPECTED) return ERR_NACK;

    ret = accel_write_reg(ACC_REG_PWR_CONF, ACC_PWR_ACTIVE);
    if (ret != ERR_OK) return ret;
    BSP_Delay_cycles(400000U);

    ret = accel_write_reg(ACC_REG_PWR_CTRL, ACC_PWR_ON);
    if (ret != ERR_OK) return ret;
    BSP_Delay_cycles(800000U);

    ret = accel_write_reg(ACC_REG_RANGE, g_accel_range_id);
    if (ret != ERR_OK) return ret;
    return accel_write_reg(ACC_REG_CONF, BMI088_ACCEL_CONF);
}

int Imu_InitAccelOnly(void)
{
    int ret;

    g_imu_mode = IMU_MODE_OFF;
    ret = accel_init_common();
    if (ret != ERR_OK) return ret;

    /* Gyro is unused by this application; suspend it after accel startup. */
    (void)gyro_write_reg(GYRO_REG_LPM1, GYRO_LPM1_SUSPEND);
    g_imu_mode = IMU_MODE_ACCEL_ONLY;
    return ERR_OK;
}

int Imu_Init(void)
{
    uint8_t id;
    int ret = accel_init_common();
    if (ret != ERR_OK) {
        g_imu_mode = IMU_MODE_OFF;
        return ret;
    }

    ret = gyro_read_reg(GYRO_REG_CHIP_ID, &id);
    if ((ret != ERR_OK) || (id != GYRO_CHIP_ID_EXPECTED)) {
        g_imu_mode = IMU_MODE_ACCEL_ONLY;
        return (ret != ERR_OK) ? ret : ERR_NACK;
    }
    ret = gyro_write_reg(GYRO_REG_RANGE, g_gyro_range_id);
    if (ret == ERR_OK) {
        ret = gyro_write_reg(GYRO_REG_BANDWIDTH, BMI088_GYRO_BANDWIDTH);
    }
    if (ret != ERR_OK) {
        g_imu_mode = IMU_MODE_ACCEL_ONLY;
        return ret;
    }

    g_imu_mode = IMU_MODE_FULL;
    return ERR_OK;
}

int Imu_DeInit(void)
{
    if (g_imu_mode != IMU_MODE_OFF) {
        (void)accel_write_reg(ACC_REG_PWR_CTRL, ACC_PWR_ACTIVE);
        (void)gyro_write_reg(GYRO_REG_LPM1, GYRO_LPM1_SUSPEND);
    }
    g_imu_mode = IMU_MODE_OFF;
    return ERR_OK;
}

int Imu_AccelSelfTest(void)
{
    uint8_t id;
    int ret;

    if (g_imu_mode == IMU_MODE_OFF) return ERR_NOT_INIT;
    ret = accel_read_reg(ACC_REG_CHIP_ID, &id);
    if (ret != ERR_OK) return ret;
    return (id == ACC_CHIP_ID_EXPECTED) ? ERR_OK : ERR_NACK;
}

int Imu_SelfTest(void)
{
    uint8_t id;
    int ret = Imu_AccelSelfTest();
    if (ret != ERR_OK) return ret;
    if (g_imu_mode != IMU_MODE_FULL) return ERR_OK;

    ret = gyro_read_reg(GYRO_REG_CHIP_ID, &id);
    if (ret != ERR_OK) return ret;
    return (id == GYRO_CHIP_ID_EXPECTED) ? ERR_OK : ERR_NACK;
}

Imu_Mode_t Imu_GetMode(void)
{
    return g_imu_mode;
}

int Imu_IsAccelDataReady(bool *ready)
{
    uint8_t status;
    int ret;

    if (ready == NULL) return ERR_PARAM;
    if (g_imu_mode == IMU_MODE_OFF) return ERR_NOT_INIT;
    ret = accel_read_reg(ACC_REG_STATUS, &status);
    if (ret != ERR_OK) return ret;
    *ready = ((status & ACC_STATUS_DATA_READY) != 0U);
    return ERR_OK;
}

/* ================================================================
 *  数据读取 API
 * ================================================================ */

int Imu_ReadAccel(Imu_Vec3_t *data)
{
    int     ret;
    uint8_t raw[6];

    if (data == NULL) return ERR_PARAM;
    if (g_imu_mode == IMU_MODE_OFF) return ERR_NOT_INIT;

    ret = BSP_SPI_CS_Accel_Enable();
    if (ret != ERR_OK) return ret;

    BSP_SPI_Transfer(0x80 | ACC_REG_DATA, NULL);
    BSP_SPI_Transfer(0xFF, NULL);       /* 加速度计 dummy byte */
    BSP_SPI_ReadBurst(raw, 6);

    BSP_SPI_CS_Accel_Disable();

    return convert_raw(raw, k_accel_scale, g_accel_range_id, data);
}

int Imu_ReadGyro(Imu_Vec3_t *data)
{
    int     ret;
    uint8_t raw[6];

    if (data == NULL) return ERR_PARAM;
    if (g_imu_mode != IMU_MODE_FULL) return ERR_NOT_INIT;

    ret = BSP_SPI_CS_Gyro_Enable();
    if (ret != ERR_OK) return ret;

    BSP_SPI_Transfer(0x80 | GYRO_REG_DATA, NULL);
    BSP_SPI_ReadBurst(raw, 6);

    BSP_SPI_CS_Gyro_Disable();

    return convert_raw(raw, k_gyro_scale, g_gyro_range_id, data);
}

int Imu_ReadTemp(float *temp)
{
    int     ret;
    uint8_t msb, lsb;
    int16_t temp_11bit;

    if (temp == NULL) return ERR_PARAM;
    if (g_imu_mode == IMU_MODE_OFF) return ERR_NOT_INIT;

    ret = accel_read_reg(ACC_REG_TEMP_MSB, &msb);
    if (ret != ERR_OK) return ret;

    ret = accel_read_reg(ACC_REG_TEMP_LSB, &lsb);
    if (ret != ERR_OK) return ret;

    temp_11bit = (int16_t)((uint16_t)(msb << 3) | (lsb >> 5));
    if (temp_11bit > TEMP_11BIT_MAX) {
        temp_11bit -= TEMP_11BIT_RANGE;
    }

    *temp = (float)temp_11bit * TEMP_SCALE_C + TEMP_OFFSET_C;
    return ERR_OK;
}
