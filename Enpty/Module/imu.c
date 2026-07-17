/**
 * @file    imu.c
 * @brief   Non-blocking BMI088 initialization and sampling module
 * @version 2.0
 * @date    2026-07-15
 */

#include "imu.h"

#include <stddef.h>

#include "BSP/bsp_spi.h"
#include "Config/config_board.h"
#include "Config/config_errors.h"
#include "System/sys_time.h"

#define IMU_SPI_TIMEOUT_MS       2U
#define IMU_MODE_SWITCH_DELAY_MS 1U
#define IMU_WRITE_DELAY_MS       1U

#define ACC_REG_CHIP_ID   0x00U
#define ACC_REG_DATA      0x12U
#define ACC_REG_TEMP_MSB  0x22U
#define ACC_REG_TEMP_LSB  0x23U
#define ACC_REG_CONF      0x40U
#define ACC_REG_RANGE     0x41U
#define ACC_REG_PWR_CONF  0x7CU
#define ACC_REG_PWR_CTRL  0x7DU
#define GYRO_REG_CHIP_ID  0x00U
#define GYRO_REG_DATA     0x02U
#define GYRO_REG_RANGE    0x0FU
#define GYRO_REG_BANDWIDTH 0x10U

#define ACC_CHIP_ID_EXPECTED  0x1EU
#define GYRO_CHIP_ID_EXPECTED 0x0FU
#define ACC_PWR_ACTIVE        0x00U
#define ACC_PWR_ON            0x04U
#define TEMP_11BIT_MAX        1023
#define TEMP_11BIT_RANGE      2048

typedef enum {
    IMU_STATE_MODE_START = 0,
    IMU_STATE_MODE_WAIT,
    IMU_STATE_MODE_DELAY,
    IMU_STATE_ACCEL_ID_START,
    IMU_STATE_ACCEL_ID_WAIT,
    IMU_STATE_GYRO_ID_START,
    IMU_STATE_GYRO_ID_WAIT,
    IMU_STATE_INIT_WRITE_START,
    IMU_STATE_INIT_WRITE_WAIT,
    IMU_STATE_INIT_WRITE_DELAY,
    IMU_STATE_ACCEL_START,
    IMU_STATE_ACCEL_WAIT,
    IMU_STATE_GYRO_WAIT,
    IMU_STATE_SAMPLE_COMMIT,
    IMU_STATE_TEMP_MSB_START,
    IMU_STATE_TEMP_MSB_WAIT,
    IMU_STATE_TEMP_LSB_WAIT,
    IMU_STATE_FAULT,
} Imu_State_t;

typedef struct {
    BSP_SPI_Target_t target;
    uint8_t reg;
    uint8_t value;
} Imu_WriteStep_t;

static const Imu_WriteStep_t k_init_steps[] = {
    {BSP_SPI_TARGET_ACCEL, ACC_REG_PWR_CONF, ACC_PWR_ACTIVE},
    {BSP_SPI_TARGET_ACCEL, ACC_REG_PWR_CTRL, ACC_PWR_ON},
    {BSP_SPI_TARGET_ACCEL, ACC_REG_RANGE, BMI088_ACCEL_RANGE},
    {BSP_SPI_TARGET_ACCEL, ACC_REG_CONF, BMI088_ACCEL_CONF},
    {BSP_SPI_TARGET_GYRO, GYRO_REG_RANGE, BMI088_GYRO_RANGE},
    {BSP_SPI_TARGET_GYRO, GYRO_REG_BANDWIDTH, BMI088_GYRO_BANDWIDTH},
};

static const float k_accel_scale[] = {
    0.0916f, 0.183f, 0.366f, 0.732f,
};

static const float k_gyro_scale[] = {
    2000.0f / 32768.0f, 1000.0f / 32768.0f,
    500.0f / 32768.0f, 250.0f / 32768.0f, 125.0f / 32768.0f,
};

static uint8_t G_imu_rx[BSP_SPI_MAX_TRANSFER_SIZE];
static Imu_Sample_t G_imu_sample;
static Imu_Status_t G_imu_status;
static Imu_State_t G_imu_state;
static uint32_t G_imu_wait_until_ms;
static uint8_t G_imu_write_index;
static uint8_t G_imu_accel_id;
static uint8_t G_imu_gyro_id;
static uint8_t G_imu_temp_msb;
static bool G_imu_temperature_requested;

static int start_transfer(BSP_SPI_Target_t target, uint8_t reg,
                          uint8_t length, bool accel_dummy)
{
    uint8_t tx[BSP_SPI_MAX_TRANSFER_SIZE];
    uint8_t index;

    if ((length == 0U) || (length > BSP_SPI_MAX_TRANSFER_SIZE)) {
        return ERR_RANGE;
    }
    tx[0] = (uint8_t)(reg | 0x80U);
    for (index = 1U; index < length; index++) tx[index] = 0xFFU;
    (void)accel_dummy;
    return BSP_SPI_TransferAsync(target, tx, G_imu_rx, length,
                                 IMU_SPI_TIMEOUT_MS);
}

static int start_write(const Imu_WriteStep_t *step)
{
    uint8_t tx[2];

    if (step == NULL) return ERR_PARAM;
    tx[0] = step->reg;
    tx[1] = step->value;
    return BSP_SPI_TransferAsync(step->target, tx, G_imu_rx, 2U,
                                 IMU_SPI_TIMEOUT_MS);
}

static int transfer_result(void)
{
    int ret = BSP_SPI_Service();

    if (ret == ERR_BUSY) return ERR_BUSY;
    if (ret != ERR_OK) {
        G_imu_status.fault_count++;
        G_imu_status.last_error = ret;
        G_imu_state = IMU_STATE_FAULT;
        return ret;
    }
    return ERR_OK;
}

static int set_delay(uint16_t delay_ms, Imu_State_t next_state)
{
    uint32_t now_ms;
    int ret = SysTime_GetMs(&now_ms);

    if (ret != ERR_OK) return ret;
    G_imu_wait_until_ms = now_ms + delay_ms;
    G_imu_state = next_state;
    return ERR_BUSY;
}

static int delay_elapsed(bool *elapsed)
{
    uint32_t now_ms;
    int ret;

    if (elapsed == NULL) return ERR_PARAM;
    ret = SysTime_GetMs(&now_ms);
    if (ret != ERR_OK) return ret;
    *elapsed = ((int32_t)(now_ms - G_imu_wait_until_ms) >= 0);
    return ERR_OK;
}

static int convert_vector(const uint8_t *raw, float scale, Imu_Vec3_t *out)
{
    int16_t x_raw;
    int16_t y_raw;
    int16_t z_raw;

    if ((raw == NULL) || (out == NULL)) return ERR_PARAM;
    x_raw = (int16_t)(((uint16_t)raw[1] << 8U) | raw[0]);
    y_raw = (int16_t)(((uint16_t)raw[3] << 8U) | raw[2]);
    z_raw = (int16_t)(((uint16_t)raw[5] << 8U) | raw[4]);
    out->x = (float)x_raw * scale;
    out->y = (float)y_raw * scale;
    out->z = (float)z_raw * scale;
    return ERR_OK;
}

static int service_mode_switch(void)
{
    bool elapsed;
    int ret;

    if (G_imu_state == IMU_STATE_MODE_START) {
        ret = start_transfer(BSP_SPI_TARGET_ACCEL, ACC_REG_CHIP_ID, 2U, true);
        if (ret != ERR_OK) return ret;
        G_imu_state = IMU_STATE_MODE_WAIT;
        return ERR_BUSY;
    }
    if (G_imu_state == IMU_STATE_MODE_WAIT) {
        ret = transfer_result();
        if (ret != ERR_OK) return ret;
        return set_delay(IMU_MODE_SWITCH_DELAY_MS, IMU_STATE_MODE_DELAY);
    }
    ret = delay_elapsed(&elapsed);
    if (ret != ERR_OK) return ret;
    if (!elapsed) return ERR_BUSY;
    G_imu_state = IMU_STATE_ACCEL_ID_START;
    return ERR_BUSY;
}

static int service_identity(void)
{
    int ret;

    if (G_imu_state == IMU_STATE_ACCEL_ID_START) {
        ret = start_transfer(BSP_SPI_TARGET_ACCEL, ACC_REG_CHIP_ID, 3U, true);
        if (ret != ERR_OK) return ret;
        G_imu_state = IMU_STATE_ACCEL_ID_WAIT;
        return ERR_BUSY;
    }
    if (G_imu_state == IMU_STATE_ACCEL_ID_WAIT) {
        ret = transfer_result();
        if (ret != ERR_OK) return ret;
        G_imu_accel_id = G_imu_rx[2];
        if (G_imu_accel_id != ACC_CHIP_ID_EXPECTED) return ERR_NACK;
        G_imu_state = IMU_STATE_GYRO_ID_START;
        return ERR_BUSY;
    }
    if (G_imu_state == IMU_STATE_GYRO_ID_START) {
        ret = start_transfer(BSP_SPI_TARGET_GYRO, GYRO_REG_CHIP_ID, 2U, false);
        if (ret != ERR_OK) return ret;
        G_imu_state = IMU_STATE_GYRO_ID_WAIT;
        return ERR_BUSY;
    }
    ret = transfer_result();
    if (ret != ERR_OK) return ret;
    G_imu_gyro_id = G_imu_rx[1];
    if (G_imu_gyro_id != GYRO_CHIP_ID_EXPECTED) return ERR_NACK;
    G_imu_state = IMU_STATE_INIT_WRITE_START;
    return ERR_BUSY;
}

static int service_init_writes(void)
{
    bool elapsed;
    int ret;

    if (G_imu_state == IMU_STATE_INIT_WRITE_START) {
        ret = start_write(&k_init_steps[G_imu_write_index]);
        if (ret != ERR_OK) return ret;
        G_imu_state = IMU_STATE_INIT_WRITE_WAIT;
        return ERR_BUSY;
    }
    if (G_imu_state == IMU_STATE_INIT_WRITE_WAIT) {
        ret = transfer_result();
        if (ret != ERR_OK) return ret;
        G_imu_write_index++;
        if (G_imu_write_index >=
            (uint8_t)(sizeof(k_init_steps) / sizeof(k_init_steps[0]))) {
            G_imu_status.ready = true;
            G_imu_state = IMU_STATE_ACCEL_START;
            return ERR_BUSY;
        }
        return set_delay(IMU_WRITE_DELAY_MS, IMU_STATE_INIT_WRITE_DELAY);
    }
    ret = delay_elapsed(&elapsed);
    if (ret != ERR_OK) return ret;
    if (!elapsed) return ERR_BUSY;
    G_imu_state = IMU_STATE_INIT_WRITE_START;
    return ERR_BUSY;
}

static int start_accel_or_temperature(void)
{
    int ret;

    if (G_imu_temperature_requested) {
        ret = start_transfer(BSP_SPI_TARGET_ACCEL, ACC_REG_TEMP_MSB, 3U, true);
        if (ret == ERR_OK) G_imu_state = IMU_STATE_TEMP_MSB_WAIT;
    } else {
        ret = start_transfer(BSP_SPI_TARGET_ACCEL, ACC_REG_DATA, 8U, true);
        if (ret == ERR_OK) G_imu_state = IMU_STATE_ACCEL_WAIT;
    }
    return (ret == ERR_OK) ? ERR_BUSY : ret;
}

/** @brief Publish one complete six-axis sample with a coherent timestamp. */
static int commit_sample(void)
{
    SysTime_Stamp_t stamp;
    int ret = SysTime_GetStamp(&stamp);

    if (ret != ERR_OK) return ret;
    G_imu_sample.timestamp_ms = stamp.time_ms;
    G_imu_sample.timestamp_counter_us = stamp.counter_us;
    G_imu_sample.sequence++;
    G_imu_status.sample_sequence = G_imu_sample.sequence;
    G_imu_state = IMU_STATE_ACCEL_START;
    ret = start_accel_or_temperature();
    if (ret != ERR_BUSY) return ret;
    return ERR_OK;
}

static int service_sample(void)
{
    int ret;

    if (G_imu_state == IMU_STATE_ACCEL_START) {
        return start_accel_or_temperature();
    }
    if (G_imu_state == IMU_STATE_SAMPLE_COMMIT) return commit_sample();
    if (G_imu_state == IMU_STATE_ACCEL_WAIT) {
        ret = transfer_result();
        if (ret != ERR_OK) return ret;
        ret = convert_vector(&G_imu_rx[2], k_accel_scale[BMI088_ACCEL_RANGE],
                             &G_imu_sample.accel_mg);
        if (ret != ERR_OK) return ret;
        ret = start_transfer(BSP_SPI_TARGET_GYRO, GYRO_REG_DATA, 7U, false);
        if (ret != ERR_OK) return ret;
        G_imu_state = IMU_STATE_GYRO_WAIT;
        return ERR_BUSY;
    }
    ret = transfer_result();
    if (ret != ERR_OK) return ret;
    ret = convert_vector(&G_imu_rx[1], k_gyro_scale[BMI088_GYRO_RANGE],
                         &G_imu_sample.gyro_dps);
    if (ret != ERR_OK) return ret;
    G_imu_state = IMU_STATE_SAMPLE_COMMIT;
    return commit_sample();
}

static int service_temperature(void)
{
    int16_t temperature_raw;
    int ret = transfer_result();

    if (ret != ERR_OK) return ret;
    if (G_imu_state == IMU_STATE_TEMP_MSB_WAIT) {
        G_imu_temp_msb = G_imu_rx[2];
        ret = start_transfer(BSP_SPI_TARGET_ACCEL, ACC_REG_TEMP_LSB, 3U, true);
        if (ret != ERR_OK) return ret;
        G_imu_state = IMU_STATE_TEMP_LSB_WAIT;
        return ERR_BUSY;
    }
    temperature_raw = (int16_t)(((uint16_t)G_imu_temp_msb << 3U) |
                                (G_imu_rx[2] >> 5U));
    if (temperature_raw > TEMP_11BIT_MAX) temperature_raw -= TEMP_11BIT_RANGE;
    G_imu_sample.temperature_c = (float)temperature_raw * 0.125f + 23.0f;
    G_imu_sample.temperature_valid = true;
    G_imu_temperature_requested = false;
    G_imu_state = IMU_STATE_ACCEL_START;
    return start_accel_or_temperature();
}

static int record_service_result(int result)
{
    if ((result == ERR_OK) || (result == ERR_BUSY)) return result;
    if (G_imu_state != IMU_STATE_FAULT) {
        G_imu_status.fault_count++;
        G_imu_status.last_error = result;
        G_imu_state = IMU_STATE_FAULT;
        (void)BSP_SPI_Abort();
    }
    return result;
}

int Imu_Init(void)
{
    if (G_imu_status.initialized) return ERR_BUSY;
    G_imu_sample = (Imu_Sample_t){0};
    G_imu_status = (Imu_Status_t){0};
    G_imu_state = IMU_STATE_MODE_START;
    G_imu_write_index = 0U;
    G_imu_temperature_requested = false;
    G_imu_status.initialized = true;
    G_imu_status.last_error = ERR_OK;
    return ERR_OK;
}

int Imu_DeInit(void)
{
    if (!G_imu_status.initialized) return ERR_NOT_INIT;
    (void)BSP_SPI_Abort();
    G_imu_status.initialized = false;
    G_imu_status.ready = false;
    return ERR_OK;
}

int Imu_SelfTest(void)
{
    if (!G_imu_status.initialized) return ERR_NOT_INIT;
    if (!G_imu_status.ready) return ERR_BUSY;
    if ((G_imu_accel_id != ACC_CHIP_ID_EXPECTED) ||
        (G_imu_gyro_id != GYRO_CHIP_ID_EXPECTED)) return ERR_NACK;
    return ERR_OK;
}

int Imu_Service(void)
{
    int ret;

    if (!G_imu_status.initialized) return ERR_NOT_INIT;
    if (G_imu_state == IMU_STATE_FAULT) return G_imu_status.last_error;
    if (G_imu_state <= IMU_STATE_MODE_DELAY) ret = service_mode_switch();
    else if (G_imu_state <= IMU_STATE_GYRO_ID_WAIT) ret = service_identity();
    else if (G_imu_state <= IMU_STATE_INIT_WRITE_DELAY) {
        ret = service_init_writes();
    } else if ((G_imu_state == IMU_STATE_TEMP_MSB_WAIT) ||
               (G_imu_state == IMU_STATE_TEMP_LSB_WAIT)) {
        ret = service_temperature();
    } else {
        ret = service_sample();
    }
    return record_service_result(ret);
}

int Imu_RequestTemperature(void)
{
    if (!G_imu_status.initialized) return ERR_NOT_INIT;
    if (!G_imu_status.ready) return ERR_BUSY;
    if (G_imu_temperature_requested) return ERR_BUSY;
    G_imu_temperature_requested = true;
    return ERR_OK;
}

int Imu_GetSample(Imu_Sample_t *sample)
{
    if (sample == NULL) return ERR_PARAM;
    if (!G_imu_status.initialized) return ERR_NOT_INIT;
    if (!G_imu_status.ready || (G_imu_sample.sequence == 0U)) return ERR_BUSY;
    *sample = G_imu_sample;
    return ERR_OK;
}

int Imu_GetStatus(Imu_Status_t *status)
{
    if (status == NULL) return ERR_PARAM;
    if (!G_imu_status.initialized) return ERR_NOT_INIT;
    *status = G_imu_status;
    return ERR_OK;
}

int Imu_ReadAccel(Imu_Vec3_t *data)
{
    if (data == NULL) return ERR_PARAM;
    if (!G_imu_status.initialized) return ERR_NOT_INIT;
    if (G_imu_sample.sequence == 0U) return ERR_BUSY;
    *data = G_imu_sample.accel_mg;
    return ERR_OK;
}

int Imu_ReadGyro(Imu_Vec3_t *data)
{
    if (data == NULL) return ERR_PARAM;
    if (!G_imu_status.initialized) return ERR_NOT_INIT;
    if (G_imu_sample.sequence == 0U) return ERR_BUSY;
    *data = G_imu_sample.gyro_dps;
    return ERR_OK;
}

int Imu_ReadTemp(float *temperature_c)
{
    if (temperature_c == NULL) return ERR_PARAM;
    if (!G_imu_status.initialized) return ERR_NOT_INIT;
    if (!G_imu_sample.temperature_valid) return ERR_BUSY;
    *temperature_c = G_imu_sample.temperature_c;
    return ERR_OK;
}
