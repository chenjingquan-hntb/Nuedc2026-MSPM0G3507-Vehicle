/**
 * @file    app_gimbal_runtime_services.c
 * @brief   Ordered gimbal service initialization and safe rollback
 * @version 1.0
 * @date    2026-07-17
 */

#include "app_gimbal_runtime_services.h"

#include <stddef.h>

#include "App/app_gimbal_imu.h"
#include "App/app_gimbal_target.h"
#include "App/app_health.h"
#include "BSP/bsp_can.h"
#include "BSP/bsp_i2c.h"
#include "BSP/bsp_maixcam_uart.h"
#include "BSP/bsp_spi.h"
#include "BSP/bsp_uart.h"
#include "Config/config_errors.h"
#include "Module/attitude.h"
#include "Module/imu.h"
#include "Module/oled.h"
#include "Module/qd4310_motor.h"
#include "Module/vision_comm.h"
#include "System/sys_debug.h"
#include "System/sys_event.h"

static int record_first_error(int result, int *first_error)
{
    if (first_error == NULL) return ERR_PARAM;
    if ((result != ERR_OK) && (result != ERR_NOT_INIT) &&
        (*first_error == ERR_OK)) *first_error = result;
    return ERR_OK;
}

static int initialize_non_can_services(bool *oled_degraded)
{
    int ret = Event_Init();

    if (oled_degraded == NULL) return ERR_PARAM;
    if (ret != ERR_OK) return ret;
    ret = BSP_SPI_Init();
    if (ret != ERR_OK) return ret;
    ret = BSP_UART_Init();
    if (ret != ERR_OK) return ret;
    ret = BSP_MaixcamUART_Init();
    if (ret != ERR_OK) return ret;
    ret = BSP_I2C_Init();
    if (ret != ERR_OK) return ret;
    ret = Debug_Init();
    if (ret != ERR_OK) return ret;
    ret = VisionComm_Init();
    if (ret != ERR_OK) return ret;
    ret = Imu_Init();
    if (ret != ERR_OK) return ret;
    ret = Attitude_Init();
    if (ret != ERR_OK) return ret;
    ret = Attitude_SetMotionExpected(false);
    if (ret != ERR_OK) return ret;
    ret = AppGimbalImu_Init();
    if (ret != ERR_OK) return ret;
    ret = AppGimbalTarget_Init();
    if (ret != ERR_OK) return ret;
    ret = Oled_Init();
    *oled_degraded = (ret != ERR_OK);
    return AppHealth_Init();
}

static int initialize_motor_services(bool *startup_safe_stop)
{
    int disable_ret;
    int service_ret;
    int ret;

    if (startup_safe_stop == NULL) return ERR_PARAM;
    ret = BSP_CAN_Init();
    if (ret != ERR_OK) return ret;
    ret = Qd4310_Init();
    if (ret != ERR_OK) return ret;
    disable_ret = Qd4310_DisableAll();
    service_ret = BSP_CAN_Service();
    *startup_safe_stop = (disable_ret != ERR_OK) ||
                         (service_ret != ERR_OK);
    return ERR_OK;
}

int AppGimbalRuntimeServices_Init(bool *oled_degraded,
                                  bool *startup_safe_stop)
{
    int ret;

    if ((oled_degraded == NULL) || (startup_safe_stop == NULL)) {
        return ERR_PARAM;
    }
    *oled_degraded = false;
    *startup_safe_stop = false;
    ret = initialize_non_can_services(oled_degraded);
    if (ret != ERR_OK) return ret;
    return initialize_motor_services(startup_safe_stop);
}

int AppGimbalRuntimeServices_DeInit(void)
{
    int first_error = ERR_OK;
    int motor_ret;

    (void)record_first_error(AppHealth_DeInit(), &first_error);
    (void)record_first_error(Oled_DeInit(), &first_error);
    (void)record_first_error(AppGimbalTarget_DeInit(), &first_error);
    (void)record_first_error(AppGimbalImu_DeInit(), &first_error);
    (void)record_first_error(Attitude_DeInit(), &first_error);
    (void)record_first_error(Imu_DeInit(), &first_error);
    (void)record_first_error(VisionComm_DeInit(), &first_error);
    motor_ret = Qd4310_DeInit();
    (void)record_first_error(motor_ret, &first_error);
    if ((motor_ret == ERR_BUSY) || (motor_ret == ERR_COMM_LOST) ||
        (motor_ret == ERR_TIMEOUT)) return first_error;
    (void)record_first_error(BSP_CAN_DeInit(), &first_error);
    (void)record_first_error(Debug_DeInit(), &first_error);
    (void)record_first_error(BSP_I2C_DeInit(), &first_error);
    (void)record_first_error(BSP_UART_DeInit(), &first_error);
    (void)record_first_error(BSP_MaixcamUART_DeInit(), &first_error);
    (void)record_first_error(BSP_SPI_DeInit(), &first_error);
    return first_error;
}
