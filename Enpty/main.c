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

int main(void)
{
    SYSCFG_DL_init();
    AppTick_Init();

    int ret = AppScheduler_Init();
    if (ret != 0) {
        /* 调度器初始化失败 → 死循环 + 硬件断点 */
        while (1) {
            __BKPT(0);
        }
    }

    /*
     * ---- 注册所有软件级周期任务（后续模块在此注册）----
     *
     * 推荐 offset 约定:
     *   offset=0  period=1ms   → 高速控制环 (PID/编码器)
     *   offset=1  period=2ms   → 传感器轮询 (IMU)
     *   offset=0  period=10ms  → 状态机推进
     *   offset=0  period=50ms  → 串口协议处理
     *
     *  注册示例:
     *  AppScheduler_RegisterTask("FSM_Step",  Fsm_Run,       10, 0, 200);
     *  AppScheduler_RegisterTask("IMU_Read",  Imu_Update,     2, 1, 100);
     */

    while (1) {
        ret = AppScheduler_Run();

        if (ret == ERR_FAULT) {
            /*
             * 某任务连续失败达到阈值 → 应用层决定策略:
             *   - 非关键任务: 禁用它，继续运行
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
        /* ERR_OVERRUN: 某任务超时导致丢 tick — 记录即可，不阻断运行 */
    }
}
