/*
 * Copyright (c) 2020, Texas Instruments Incorporated
 * All rights reserved.
 */

#include "ti_msp_dl_config.h"

#include "App/app_runtime.h"
#include "Config/config_errors.h"
#include "System/sys_tick.h"
#include "System/sys_time.h"

#ifdef INCLUDE_TESTS
#include "Test/test_app.h"
#include "Test/test_line_sensor.h"
#include "Test/test_oled.h"
#include "Test/test_scheduler.h"
#include "Test/test_uart.h"

static int run_tests(void)
{
    int ret = Test_Oled_RunAll();

    if (ret == ERR_OK) ret = Test_LineSensor_RunAll();
    if (ret == ERR_OK) ret = Test_UART_RunAll();
    if (ret == ERR_OK) ret = Test_Scheduler_RunAll();
    if (ret == ERR_OK) ret = Test_App_RunAll();
    return ret;
}
#endif

int main(void)
{
    int ret;

    SYSCFG_DL_init();
    ret = AppTick_Init();
    if (ret == ERR_OK) ret = SysTime_Init();
#ifdef INCLUDE_TESTS
    if (ret == ERR_OK) ret = run_tests();
#endif
    if (ret == ERR_OK) ret = AppRuntime_Init();
    if (ret != ERR_OK) {
        __disable_irq();
        __WFI();
        return ret;
    }
    while (1) {
        (void)AppRuntime_RunOnce();
    }
}
