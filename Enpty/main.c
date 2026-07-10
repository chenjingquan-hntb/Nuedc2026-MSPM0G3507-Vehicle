/*
 * Copyright (c) 2021, Texas Instruments Incorporated
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "ti_msp_dl_config.h"
#include "System/sys_tick.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "App/app_scheduler.h"
#include "BSP/bsp_spi.h"
#include "BSP/bsp_uart.h"
#include "Module/attitude.h"
#include "Module/imu.h"
#include "System/sys_debug.h"

/* ---- IMU 传感器缓存 (由 imu_read_task 写入, imu_debug_task 读取) ---- */
static Imu_Vec3_t G_imu_accel;
static Imu_Vec3_t G_imu_gyro;
static float G_imu_temperature_c;

/**
 * @brief   读取一帧 IMU 并推进姿态解算
 * @retval  ERR_OK: 成功
 * @retval  其他: IMU 通信或姿态更新错误
 */
static int imu_read_task(void)
{
    Attitude_Sample_t attitude_sample;
    int ret;

    ret = Imu_ReadAccel(&G_imu_accel);
    if (ret != ERR_OK) return ret;

    ret = Imu_ReadGyro(&G_imu_gyro);
    if (ret != ERR_OK) return ret;

    attitude_sample.accel_mg.x = G_imu_accel.x;
    attitude_sample.accel_mg.y = G_imu_accel.y;
    attitude_sample.accel_mg.z = G_imu_accel.z;
    attitude_sample.gyro_dps.x = G_imu_gyro.x;
    attitude_sample.gyro_dps.y = G_imu_gyro.y;
    attitude_sample.gyro_dps.z = G_imu_gyro.z;
    attitude_sample.temperature_c = G_imu_temperature_c;
    attitude_sample.dt_s = (float)ATTITUDE_UPDATE_PERIOD_MS / 1000.0f;

    ret = Attitude_Update(&attitude_sample);
    if (ret != ERR_OK) return ret;

    return ERR_OK;
}

/*
 * ERR_OVERRUN 频率限制: 每 1000 次打印一次 (约 1Hz @ 1ms tick)
 * Debug_Log 阻塞 UART ~2ms，若每次 overrun 都打印会形成反馈回路
 */
#define OVERRUN_LOG_INTERVAL  1000

/**
 * @brief   以 CSV 格式输出当前六轴缓存
 * @retval  ERR_OK: 成功
 * @retval  其他: UART 输出错误
 */
static int imu_debug_task(void)
{
    return Debug_Printf("%.2f,%.2f,%.2f,%.2f,%.2f,%.2f",
                        G_imu_accel.x, G_imu_accel.y, G_imu_accel.z,
                        G_imu_gyro.x,  G_imu_gyro.y,  G_imu_gyro.z);
}

/**
 * @brief   刷新 BMI088 内置温度缓存
 * @retval  ERR_OK: 成功
 * @retval  其他: SPI 读取错误
 */
static int imu_temperature_task(void)
{
    return Imu_ReadTemp(&G_imu_temperature_c);
}

/** @brief 初始化通信、IMU 和姿态解算模块。 */
static int initialize_sensor_stack(void)
{
    int ret = BSP_SPI_Init();
    if (ret != ERR_OK) return ret;
    ret = BSP_UART_Init();
    if (ret != ERR_OK) return ret;
    ret = Debug_Init();
    if (ret != ERR_OK) return ret;
    ret = Imu_Init();
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_FATAL, "IMU", "Init failed, err=%d", ret);
        return ret;
    }
    (void)Debug_Log(LOG_INFO, "IMU", "BMI088 initialized OK");
    ret = Imu_SelfTest();
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_WARN, "IMU", "SelfTest failed, err=%d - degraded", ret);
    } else {
        (void)Debug_Log(LOG_INFO, "IMU", "SelfTest passed");
    }
    ret = Imu_ReadTemp(&G_imu_temperature_c);
    if (ret != ERR_OK) return ret;
    ret = Attitude_Init();
    if (ret != ERR_OK) return ret;
    ret = Attitude_SelfTest();
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_FATAL, "ATT", "SelfTest failed, err=%d", ret);
        return ret;
    }
    return ERR_OK;
}

/** @brief 初始化调度器并注册当前周期任务。 */
static int initialize_scheduler(void)
{
    int ret = AppScheduler_Init();
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_FATAL, "SCHED", "Init failed, err=%d", ret);
        return ret;
    }
    ret = AppScheduler_RegisterTask("IMU_Read", imu_read_task,
                                    ATTITUDE_UPDATE_PERIOD_MS, 1, 150);
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_ERROR, "SCHED", "Register IMU_Read failed, err=%d", ret);
        return ret;
    }
    ret = AppScheduler_RegisterTask("IMU_Debug", imu_debug_task, 50, 0, 1000);
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_ERROR, "SCHED", "Register IMU_Debug failed, err=%d", ret);
        return ret;
    }
    ret = AppScheduler_RegisterTask("IMU_Temp", imu_temperature_task,
                                    ATTITUDE_TEMPERATURE_PERIOD_MS, 2, 150);
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_ERROR, "SCHED", "Register IMU_Temp failed, err=%d", ret);
        return ret;
    }
    return ERR_OK;
}

/** @brief 对调度器告警做限频输出。 */
static int report_scheduler_result(int scheduler_result)
{
    static uint32_t overrun_silent = 0U;

    if (scheduler_result == ERR_OVERRUN) {
        overrun_silent++;
        if (overrun_silent >= OVERRUN_LOG_INTERVAL) {
            uint32_t total;
            uint32_t missed;
            AppScheduler_GetStats(&total, &missed, NULL);
            overrun_silent = 0U;
            return Debug_Log(LOG_WARN, "SCHED",
                             "Tick overrun: %lu total, %lu missed",
                             total, missed);
        }
    } else if (scheduler_result == ERR_FAULT) {
        const char *fault_name;
        int fault_error;
        int ret = AppScheduler_GetFaultInfo(&fault_name, &fault_error, NULL);
        if (ret != ERR_OK) {
            return ret;
        }
        return Debug_Log(LOG_ERROR, "SCHED",
                         "Task '%s' failed consecutively, err=%d",
                         fault_name, fault_error);
    }
    return ERR_OK;
}

/** @brief 初始化固件并持续运行合作式调度器。 */
int main(void)
{
    int ret;

    SYSCFG_DL_init();
    ret = AppTick_Init();
    if (ret == ERR_OK) ret = initialize_sensor_stack();
    if (ret == ERR_OK) ret = initialize_scheduler();
    if (ret != ERR_OK) {
        while (1) { __BKPT(0); }
    }
    (void)Debug_Log(LOG_INFO, "SYS", "Scheduler started, entering main loop");

    while (1) {
        ret = AppScheduler_Run();
        if (ret != ERR_OK) {
            (void)report_scheduler_result(ret);
        }
    }
}
