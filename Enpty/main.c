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
#include "App/app_scheduler.h"
#include "BSP/bsp_spi.h"
#include "BSP/bsp_uart.h"
#include "Module/imu.h"
#include "System/sys_debug.h"

/* ---- IMU 传感器缓存 (由 imu_read_task 写入, imu_debug_task 读取) ---- */
static Imu_Vec3_t g_imu_accel;
static Imu_Vec3_t g_imu_gyro;

/* ---- IMU 周期读取任务: 每 2ms ---- */
static int imu_read_task(void)
{
    int ret;

    ret = Imu_ReadAccel(&g_imu_accel);
    if (ret != ERR_OK) return ret;

    ret = Imu_ReadGyro(&g_imu_gyro);
    if (ret != ERR_OK) return ret;

    return ERR_OK;
}

/*
 * ERR_OVERRUN 频率限制: 每 1000 次打印一次 (约 1Hz @ 1ms tick)
 * Debug_Log 阻塞 UART ~2ms，若每次 overrun 都打印会形成反馈回路
 */
#define OVERRUN_LOG_INTERVAL  1000

/* ---- IMU 数据上报任务: 每 50ms, CSV 格式 ---- */
static int imu_debug_task(void)
{
    return Debug_Printf("%.2f,%.2f,%.2f,%.2f,%.2f,%.2f",
                        g_imu_accel.x, g_imu_accel.y, g_imu_accel.z,
                        g_imu_gyro.x,  g_imu_gyro.y,  g_imu_gyro.z);
}

int main(void)
{
    SYSCFG_DL_init();
    AppTick_Init();

    int ret = BSP_SPI_Init();
    if (ret != ERR_OK) {
        while (1) { __BKPT(0); }
    }

    ret = BSP_UART_Init();
    if (ret != ERR_OK) {
        while (1) { __BKPT(0); }
    }

    Debug_Init();

    ret = Imu_Init();
    if (ret != ERR_OK) {
        Debug_Log(LOG_FATAL, "IMU", "Init failed, err=%d", ret);
        while (1) { __BKPT(0); }
    }
    Debug_Log(LOG_INFO, "IMU", "BMI088 initialized OK");

    ret = Imu_SelfTest();
    if (ret != ERR_OK) {
        Debug_Log(LOG_WARN, "IMU", "SelfTest failed, err=%d — degraded", ret);
    } else {
        Debug_Log(LOG_INFO, "IMU", "SelfTest passed");
    }

    ret = AppScheduler_Init();
    if (ret != ERR_OK) {
        Debug_Log(LOG_FATAL, "SCHED", "Init failed, err=%d", ret);
        while (1) {
            __BKPT(0);
        }
    }

    Debug_Log(LOG_INFO, "SYS", "Scheduler started, entering main loop");

    /*
     * ---- 注册周期性任务 ----
     *
     * 时间槽约定:
     *   offset=0  period=1ms   → 高速控制环 (PID/编码器)
     *   offset=1  period=2ms   → 传感器轮询 (IMU)
     *   offset=0  period=10ms  → 状态机推进
     *   offset=0  period=50ms  → IMU 数据上报 (JustFloat, 20Hz)
     */

    ret = AppScheduler_RegisterTask("IMU_Read", imu_read_task, 2, 1, 150);
    if (ret != ERR_OK) {
        Debug_Log(LOG_ERROR, "SCHED", "Register IMU_Read failed, err=%d", ret);
    }

    ret = AppScheduler_RegisterTask("IMU_Debug", imu_debug_task, 50, 0, 1000);
    if (ret != ERR_OK) {
        Debug_Log(LOG_ERROR, "SCHED", "Register IMU_Debug failed, err=%d", ret);
    }

    static uint32_t s_overrun_silent = 0;

    while (1) {
        ret = AppScheduler_Run();

        if (ret == ERR_OVERRUN) {
            s_overrun_silent++;
            if (s_overrun_silent >= OVERRUN_LOG_INTERVAL) {
                uint32_t total;
                uint32_t missed;
                AppScheduler_GetStats(&total, &missed, NULL);
                Debug_Log(LOG_WARN, "SCHED",
                          "Tick overrun: %lu total, %lu missed",
                          total, missed);
                s_overrun_silent = 0;
            }
        }

        if (ret == ERR_FAULT) {
            const char *fault_name;
            int         fault_err;
            if (AppScheduler_GetFaultInfo(&fault_name, &fault_err, NULL)
                == ERR_OK) {
                Debug_Log(LOG_ERROR, "SCHED",
                          "Task '%s' failed consecutively, err=%d",
                          fault_name, fault_err);
            }
        }
    }
}
