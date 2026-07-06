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

int main(void)
{
    SYSCFG_DL_init();  // GPIO + 时钟 + TIMG12 外设初始化（不启动计数）

    AppTick_Init();    // 启动 1ms 时基 (TTA 时间基础)

    /*
     * LED 功能验证：使用非阻塞 tick 实现 1s 间隔闪烁
     *
     * LED1 (PB22) 在 PWM 初始化中被 clearPins + enableOutput，
     * DL_GPIO_togglePins 每次调用翻转引脚电平：
     *   周期: toggle → 1s → toggle → 1s → toggle
     *   LED 亮/灭各 1s，完整闪烁周期 2s
     */
    uint32_t led_timer = AppTick_Get();
    while (1) {
        if (AppTick_CheckElapsed(led_timer, 1000)) {
            led_timer = AppTick_Get();
            DL_GPIO_togglePins(LED1_PORT, LED1_PIN_22_PIN);
        }
        /* 后续非阻塞任务在此插入，由 TTA 调度器驱动 */
    }
}
