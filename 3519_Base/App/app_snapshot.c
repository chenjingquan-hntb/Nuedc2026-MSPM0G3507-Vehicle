/**
 * @file    app_snapshot.c
 * @brief   Coherent sensor snapshot for strategy execution
 * @version 1.0
 * @date    2026-07-15
 */

#include "app_snapshot.h"

#include <stddef.h>

#include "Config/config_errors.h"
#include "System/sys_time.h"

static App_Snapshot_t G_app_snapshot;
static bool G_app_snapshot_initialized;

static int update_timestamp(void)
{
    int ret = SysTime_GetMs(&G_app_snapshot.timestamp_ms);

    if (ret != ERR_OK) return ret;
    G_app_snapshot.sequence++;
    return ERR_OK;
}

int AppSnapshot_Init(void)
{
    G_app_snapshot = (App_Snapshot_t){0};
    G_app_snapshot_initialized = true;
    return update_timestamp();
}

int AppSnapshot_DeInit(void)
{
    if (!G_app_snapshot_initialized) return ERR_NOT_INIT;
    G_app_snapshot = (App_Snapshot_t){0};
    G_app_snapshot_initialized = false;
    return ERR_OK;
}

int AppSnapshot_SelfTest(void)
{
    if (!G_app_snapshot_initialized) return ERR_NOT_INIT;
    return ERR_OK;
}

int AppSnapshot_UpdateImu(const Imu_Vec3_t *accel, const Imu_Vec3_t *gyro,
                          float temperature_c)
{
    if ((accel == NULL) || (gyro == NULL)) return ERR_PARAM;
    if (!G_app_snapshot_initialized) return ERR_NOT_INIT;
    G_app_snapshot.accel_mg = *accel;
    G_app_snapshot.gyro_dps = *gyro;
    G_app_snapshot.temperature_c = temperature_c;
    G_app_snapshot.imu_valid = true;
    return update_timestamp();
}

int AppSnapshot_UpdateLine(const LineSensor_Data_t *line)
{
    if (line == NULL) return ERR_PARAM;
    if (!G_app_snapshot_initialized) return ERR_NOT_INIT;
    G_app_snapshot.line = *line;
    G_app_snapshot.line_valid = true;
    return update_timestamp();
}

int AppSnapshot_Get(App_Snapshot_t *snapshot)
{
    if (snapshot == NULL) return ERR_PARAM;
    if (!G_app_snapshot_initialized) return ERR_NOT_INIT;
    *snapshot = G_app_snapshot;
    return ERR_OK;
}
