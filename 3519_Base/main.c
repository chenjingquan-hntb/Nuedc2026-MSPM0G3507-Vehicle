
/**
 * @file    main.c
 * @brief   3519_Base drive-only runtime entry
 * @version 1.0
 * @date    2026-07-22
 */

#include "ti_msp_dl_config.h"

#include "Config/config_params.h"
#include "App/app_runtime.h"
#define APP_ACTIVE_RUNTIME_INIT      AppRuntime_Init
#define APP_ACTIVE_RUNTIME_RUN_ONCE  AppRuntime_RunOnce

#include "Config/config_errors.h"
#include "System/sys_tick.h"
#include "System/sys_time.h"

#ifdef INCLUDE_TESTS
#include "Test/test_attitude.h"
#include "Test/test_app.h"
#include "Test/test_can.h"
#include "Test/test_button.h"
#include "Test/test_debug.h"
#include "Test/test_line_sensor.h"
#include "Test/test_menu.h"
#include "Test/test_motor_speed.h"
#include "Test/test_oled.h"
#include "Test/test_qd4310.h"
#include "Test/test_scheduler.h"
#include "Test/test_telemetry.h"
#include "Test/test_uart.h"
#include "Test/test_vision_comm.h"

static int run_tests(void)
{
    int ret = Test_Attitude_RunAll();

    if (ret == ERR_OK) ret = Test_Oled_RunAll();
    if (ret == ERR_OK) ret = Test_Button_RunAll();
    if (ret == ERR_OK) ret = Test_Menu_RunAll();
    if (ret == ERR_OK) ret = Test_MotorSpeed_RunAll();
    if (ret == ERR_OK) ret = Test_CAN_RunAll();
    if (ret == ERR_OK) ret = Test_Qd4310_RunAll();
    if (ret == ERR_OK) ret = Test_LineSensor_RunAll();
    if (ret == ERR_OK) ret = Test_Debug_RunAll();
    if (ret == ERR_OK) ret = Test_Telemetry_RunAll();
    if (ret == ERR_OK) ret = Test_UART_RunAll();
    if (ret == ERR_OK) ret = Test_VisionComm_RunAll();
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
    if (ret == ERR_OK) ret = APP_ACTIVE_RUNTIME_INIT();
    if (ret != ERR_OK) {
        __disable_irq();
        __WFI();
        return ret;
    }
    while (1) {
        (void)APP_ACTIVE_RUNTIME_RUN_ONCE();
    }
}
