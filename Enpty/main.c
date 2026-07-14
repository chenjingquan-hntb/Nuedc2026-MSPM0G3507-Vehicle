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
#include <stdbool.h>
#include "System/sys_tick.h"
#include "Config/config_errors.h"
#include "Config/config_params.h"
#include "App/app_scheduler.h"
#if APP_CAN_ENABLED
#include "BSP/bsp_can.h"
#endif
#include "BSP/bsp_i2c.h"
#include "BSP/bsp_line_sensor.h"
#include "BSP/bsp_spi.h"
#include "BSP/bsp_uart.h"
#include "Module/attitude.h"
#include "Module/imu.h"
#include "Module/line_sensor.h"
#include "Module/oled.h"
#include "System/sys_debug.h"
#ifdef INCLUDE_TESTS
#include "Test/test_line_sensor.h"
#include "Test/test_oled.h"
#endif

/* ---- IMU 传感器缓存 (由 imu_read_task 写入, imu_debug_task 读取) ---- */
static Imu_Vec3_t G_imu_accel;
static Imu_Vec3_t G_imu_gyro;
static float G_imu_temperature_c;
static bool G_line_sensor_self_test_reported;
static bool G_oled_degraded;
#if LINE_SENSOR_BOOT_CALIBRATION_TARGET != 0U
static uint8_t G_line_sensor_calibration_report_step;
#endif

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
#if APP_IMU_UART_TELEMETRY_ENABLED
static int imu_debug_task(void)
{
    return Debug_Printf("%.2f,%.2f,%.2f,%.2f,%.2f,%.2f",
                        G_imu_accel.x, G_imu_accel.y, G_imu_accel.z,
                        G_imu_gyro.x,  G_imu_gyro.y,  G_imu_gyro.z);
}
#endif

/**
 * @brief   刷新 BMI088 内置温度缓存
 * @retval  ERR_OK: 成功
 * @retval  其他: SPI 读取错误
 */
static int imu_temperature_task(void)
{
    return Imu_ReadTemp(&G_imu_temperature_c);
}

/** @brief Degrade the non-critical display without starving sensor tasks. */
static int degrade_oled(int error_code)
{
    if (error_code == ERR_OK) return ERR_PARAM;
    if (!G_oled_degraded) {
        G_oled_degraded = true;
        (void)Debug_Log(LOG_ERROR, "OLED", "Display degraded, err=%d", error_code);
    }
    return ERR_OK;
}

/** @brief Advance one non-blocking OLED transfer state. */
static int oled_service_task(void)
{
    int ret;

    if (G_oled_degraded) return ERR_OK;
    ret = Oled_Service();
    return (ret == ERR_OK) ? ERR_OK : degrade_oled(ret);
}

/** @brief Map line processing state to the display contract. */
static int map_line_status(LineSensor_Status_t status,
                           Oled_LineStatus_t *display_status)
{
    if (display_status == NULL) return ERR_PARAM;

    switch (status) {
        case LINE_SENSOR_STATUS_CALIBRATION_INVALID:
            *display_status = OLED_LINE_STATUS_CALIBRATION_INVALID;
            break;
        case LINE_SENSOR_STATUS_VALID:
            *display_status = OLED_LINE_STATUS_VALID;
            break;
        case LINE_SENSOR_STATUS_LOST:
            *display_status = OLED_LINE_STATUS_LOST;
            break;
        case LINE_SENSOR_STATUS_WIDE_LINE:
            *display_status = OLED_LINE_STATUS_WIDE_LINE;
            break;
        case LINE_SENSOR_STATUS_STALE:
            *display_status = OLED_LINE_STATUS_STALE;
            break;
        case LINE_SENSOR_STATUS_HARDWARE_FAULT:
            *display_status = OLED_LINE_STATUS_HARDWARE_FAULT;
            break;
        default:
            return ERR_RANGE;
    }
    return ERR_OK;
}

/** @brief Render the latest gyro and line sensor snapshots to the OLED. */
static int oled_display_task(void)
{
    Oled_SensorData_t display_data = {0};
    LineSensor_Data_t line_data;
    uint8_t channel;
    int ret;

    if (G_oled_degraded) return ERR_OK;
    ret = LineSensor_GetData(&line_data);
    if (ret == ERR_BUSY) return ERR_OK;
    if (ret != ERR_OK) return ret;
    display_data.gyro_x_dps = G_imu_gyro.x;
    display_data.gyro_y_dps = G_imu_gyro.y;
    display_data.gyro_z_dps = G_imu_gyro.z;
    for (channel = 0U; channel < LINE_SENSOR_CHANNEL_COUNT; channel++) {
        display_data.line_raw[channel] = line_data.raw[channel];
    }
    display_data.line_sequence = line_data.sequence;
    display_data.line_position_0p1_mm = line_data.position_0p1_mm;
    display_data.line_mask = line_data.digital_mask;
    ret = map_line_status(line_data.status, &display_data.line_status);
    if (ret != ERR_OK) return ret;
    ret = Oled_ShowSensorData(&display_data);
    if (ret == ERR_BUSY) return ERR_OK;
    return (ret == ERR_OK) ? ERR_OK : degrade_oled(ret);
}

#if APP_CAN_ENABLED
/** @brief Advance bounded CAN transmit and receive work. */
static int can_service_task(void)
{
    return BSP_CAN_Service();
}
#endif

/** @brief Process the latest complete 8-channel line sensor frame. */
static int line_sensor_service_task(void)
{
    int ret = LineSensor_Service();
    if (ret == ERR_BUSY) return ERR_OK;
    return ret;
}

/** @brief Emit one bounded fragment of the selected calibration surface. */
#if LINE_SENSOR_BOOT_CALIBRATION_TARGET != 0U
static int report_line_sensor_calibration(const LineSensor_Calibration_t *calibration)
{
    if (calibration == NULL) return ERR_PARAM;
    const uint16_t *values;
    uint8_t index;
    int ret;

#if LINE_SENSOR_BOOT_CALIBRATION_TARGET == 1U
    values = calibration->background;
#else
    values = calibration->line;
#endif
    index = G_line_sensor_calibration_report_step;
    if (index >= LINE_SENSOR_CHANNEL_COUNT) return ERR_OK;
#if LINE_SENSOR_BOOT_CALIBRATION_TARGET == 1U
    ret = Debug_Printf("B%u=%u", (unsigned int)index + 1U,
                       (unsigned int)values[index]);
#else
    ret = Debug_Printf("L%u=%u", (unsigned int)index + 1U,
                       (unsigned int)values[index]);
#endif
    if (ret == ERR_OK) G_line_sensor_calibration_report_step++;
    return ret;
}
#endif

/** @brief Report deferred self-test and boot calibration results once. */
static int line_sensor_report_task(void)
{
    LineSensor_Calibration_t calibration;
    LineSensor_CalibrationState_t state;
    uint16_t sample_count;
    int ret;

    if (!G_line_sensor_self_test_reported) {
        ret = LineSensor_SelfTest();
        if (ret == ERR_BUSY) return ERR_OK;
        if (ret != ERR_OK) return ret;
        ret = Debug_Printf("LINE OK");
        if (ret == ERR_OK) G_line_sensor_self_test_reported = true;
        return ret;
    }
#if LINE_SENSOR_BOOT_CALIBRATION_TARGET != 0U
    ret = LineSensor_GetCalibrationState(&state, &sample_count);
    if (ret != ERR_OK) return ret;
    if ((state == LINE_SENSOR_CAL_STATE_COLLECTING_BACKGROUND) ||
        (state == LINE_SENSOR_CAL_STATE_COLLECTING_LINE)) return ERR_OK;
    if (state == LINE_SENSOR_CAL_STATE_FAULT) return ERR_FAULT;
    if (G_line_sensor_calibration_report_step < LINE_SENSOR_CHANNEL_COUNT) {
        ret = LineSensor_GetCalibration(&calibration);
        if (ret != ERR_OK) return ret;
        return report_line_sensor_calibration(&calibration);
    }
#else
    (void)calibration;
    (void)state;
    (void)sample_count;
#endif
    return ERR_OK;
}

/** @brief Release line sensor resources in reverse initialization order. */
static int deinitialize_line_sensor(void)
{
    int module_ret = LineSensor_DeInit();
    int bsp_ret = BSP_LineSensor_DeInit();

    if ((module_ret != ERR_OK) && (module_ret != ERR_NOT_INIT)) {
        return module_ret;
    }
    if ((bsp_ret != ERR_OK) && (bsp_ret != ERR_NOT_INIT)) return bsp_ret;
    return ERR_OK;
}

/** @brief Initialize scanner, module, and optional boot calibration. */
static int initialize_line_sensor(void)
{
    int cleanup_ret;
    int ret = BSP_LineSensor_Init();
    if (ret != ERR_OK) return ret;
    ret = LineSensor_Init();
    if (ret != ERR_OK) {
        cleanup_ret = BSP_LineSensor_DeInit();
        return (cleanup_ret == ERR_OK) ? ret : cleanup_ret;
    }
#if LINE_SENSOR_BOOT_CALIBRATION_TARGET == 1U
    ret = LineSensor_StartCalibration(LINE_SENSOR_CALIBRATION_BACKGROUND);
#elif LINE_SENSOR_BOOT_CALIBRATION_TARGET == 2U
    ret = LineSensor_StartCalibration(LINE_SENSOR_CALIBRATION_LINE);
#elif LINE_SENSOR_BOOT_CALIBRATION_TARGET == 0U
    ret = ERR_OK;
#else
#error "LINE_SENSOR_BOOT_CALIBRATION_TARGET must be 0, 1, or 2"
#endif
    if (ret != ERR_OK) {
        cleanup_ret = deinitialize_line_sensor();
        return (cleanup_ret == ERR_OK) ? ret : cleanup_ret;
    }
    G_line_sensor_self_test_reported = false;
#if LINE_SENSOR_BOOT_CALIBRATION_TARGET != 0U
    G_line_sensor_calibration_report_step = 0U;
#endif
    return ERR_OK;
}

/** @brief 初始化通信、IMU 和姿态解算模块。 */
static int initialize_sensor_stack(void)
{
    int ret = BSP_SPI_Init();
    if (ret != ERR_OK) return ret;
    ret = BSP_UART_Init();
    if (ret != ERR_OK) return ret;
    ret = BSP_I2C_Init();
    if (ret != ERR_OK) return ret;
    ret = Debug_Init();
    if (ret != ERR_OK) return ret;
#if APP_CAN_ENABLED
    ret = BSP_CAN_Init();
    if (ret != ERR_OK) return ret;
    ret = BSP_CAN_SelfTest();
    if (ret != ERR_OK) return ret;
    (void)Debug_Log(LOG_INFO, "CAN", "Classic CAN 1Mbps initialized");
#endif
    ret = initialize_line_sensor();
    if (ret != ERR_OK) return ret;
    (void)Debug_Log(LOG_INFO, "LINE", "8-channel scanner scheduled at 500Hz");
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
    ret = Oled_Init();
    if (ret != ERR_OK) return degrade_oled(ret);
    ret = Oled_SelfTest();
    if ((ret != ERR_OK) && (ret != ERR_BUSY)) return degrade_oled(ret);
    (void)Debug_Log(LOG_INFO, "OLED", "SSD1315 initialization scheduled");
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
#if APP_IMU_UART_TELEMETRY_ENABLED
    ret = AppScheduler_RegisterTask("IMU_Debug", imu_debug_task, 50, 0, 1000);
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_ERROR, "SCHED", "Register IMU_Debug failed, err=%d", ret);
        return ret;
    }
#endif
    ret = AppScheduler_RegisterTask("IMU_Temp", imu_temperature_task,
                                    ATTITUDE_TEMPERATURE_PERIOD_MS, 2, 150);
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_ERROR, "SCHED", "Register IMU_Temp failed, err=%d", ret);
        return ret;
    }
    ret = AppScheduler_RegisterTask("OLED_Service", oled_service_task,
                                    OLED_SERVICE_PERIOD_MS, 0, 100);
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_ERROR, "SCHED", "Register OLED_Service failed, err=%d", ret);
        return ret;
    }
    ret = AppScheduler_RegisterTask("OLED_Display", oled_display_task,
                                    OLED_REFRESH_PERIOD_MS, 10, 300);
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_ERROR, "SCHED", "Register OLED_Display failed, err=%d", ret);
        return ret;
    }
#if APP_CAN_ENABLED
    ret = AppScheduler_RegisterTask("CAN_Service", can_service_task,
                                    CAN_SERVICE_PERIOD_MS, 0, 100);
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_ERROR, "SCHED", "Register CAN_Service failed, err=%d", ret);
        return ret;
    }
#endif
    ret = AppScheduler_RegisterTask("LineSensor", line_sensor_service_task,
                                    LINE_SENSOR_SERVICE_PERIOD_MS, 0, 100);
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_ERROR, "SCHED", "Register LineSensor failed, err=%d", ret);
        return ret;
    }
    ret = AppScheduler_RegisterTask("LineReport", line_sensor_report_task,
                                    LINE_SENSOR_CALIBRATION_REPORT_PERIOD_MS,
                                    5, 1000);
    if (ret != ERR_OK) {
        (void)Debug_Log(LOG_ERROR, "SCHED", "Register LineReport failed, err=%d", ret);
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
#ifdef INCLUDE_TESTS
    if (ret == ERR_OK) ret = Test_LineSensor_RunAll();
    if (ret == ERR_OK) ret = Test_Oled_RunAll();
#endif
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
