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
#include "Module/imu.h"

/* ---- 板级全局传感器数据 ---- */
static Imu_Vec3_t g_imu_accel;
static Imu_Vec3_t g_imu_gyro;

/* ---- IMU 周期读取任务: 每 2ms 执行 ---- */
static int imu_read_task(void)
{
    int ret;

    ret = Imu_ReadAccel(&g_imu_accel);
    if (ret != ERR_OK) return ret;

    ret = Imu_ReadGyro(&g_imu_gyro);
    if (ret != ERR_OK) return ret;

    return ERR_OK;
}

int main(void)
{
    SYSCFG_DL_init();
    AppTick_Init();

    /* ---- BSP 层初始化 ---- */
    int ret = BSP_SPI_Init();
    if (ret != ERR_OK) {
        while (1) { __BKPT(0); }
    }

    /* ---- Module 层初始化 ---- */
    ret = Imu_Init();
    if (ret != ERR_OK) {
        while (1) { __BKPT(0); }
    }

    /* ---- Module 层自检 ---- */
    ret = Imu_SelfTest();
    if (ret != ERR_OK) {
        /* IMU 自检失败 → 降级运行: 非关键模块故障不阻断系统 */
        (void)ret;
    }

    ret = AppScheduler_Init();
    if (ret != ERR_OK) {
        while (1) {
            __BKPT(0);
        }
    }

    /*
     * ---- 注册周期性任务 ----
     *
     * 时间槽约定:
     *   offset=0  period=1ms   → 高速控制环 (PID/编码器)
     *   offset=1  period=2ms   → 传感器轮询 (IMU)
     *   offset=0  period=10ms  → 状态机推进
     *   offset=0  period=50ms  → 串口协议处理
     */

    /* IMU 传感器轮询: 每 2ms, offset=1ms (错开 1ms tick) */
    AppScheduler_RegisterTask("IMU_Read", imu_read_task, 2, 1, 150);

    while (1) {
        ret = AppScheduler_Run();

        if (ret == ERR_OVERRUN) {
            /*
             * tick 丢失: 某任务执行时间超过 1ms 导致节拍错过。
             * 记录即可，不阻断运行。
             */
        }

        if (ret == ERR_FAULT) {
            /*
             * 某任务连续失败达到阈值 (3 次) → 应用层决定策略:
             *   - 非关键任务: 禁用它 (AppScheduler_DisableTask)，继续运行
             *   - 关键任务:   进入安全模式
             */
            const char *fault_name;
            int         fault_err;
            if (AppScheduler_GetFaultInfo(&fault_name, &fault_err, NULL)
                == ERR_OK) {
                /* Debug_Log 就绪后在此打印故障信息 */
                (void)fault_name;
                (void)fault_err;
            }
        }
    }
}
