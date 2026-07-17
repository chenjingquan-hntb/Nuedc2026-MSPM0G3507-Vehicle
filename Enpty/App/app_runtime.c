#include "app_runtime.h"
#include "Config/config_params.h"
#if (APP_ACTIVE_PROFILE == APP_PROFILE_VEHICLE)
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "App/app_command.h"
#include "App/app_fsm.h"
#include "App/app_health.h"
#include "App/app_scheduler.h"
#include "App/app_snapshot.h"
#include "App/app_strategy.h"
#include "App/app_telemetry.h"
#include "Config/config_errors.h"
#include "BSP/bsp_i2c.h"
#include "BSP/bsp_line_sensor.h"
#include "BSP/bsp_spi.h"
#include "BSP/bsp_uart.h"
#if APP_CAN_ENABLED
#include "BSP/bsp_can.h"
#endif
#include "Module/attitude.h"
#include "Module/imu.h"
#include "Module/line_sensor.h"
#include "Module/oled.h"
#include "System/sys_debug.h"
#include "System/sys_event.h"
#define APP_RUNTIME_OVERRUN_LOG_INTERVAL 1000U
static Imu_Vec3_t G_runtime_accel;
static Imu_Vec3_t G_runtime_gyro;
static float G_runtime_temperature_c;
static uint32_t G_runtime_imu_sequence;
static bool G_runtime_line_reported;
static bool G_runtime_oled_degraded;
static bool G_runtime_system_ready;
static bool G_runtime_initialized;
#if LINE_SENSOR_BOOT_CALIBRATION_TARGET != 0U
static uint8_t G_runtime_calibration_report_step;
#endif
static int event_dispatch_task(void)
{
    return Event_Dispatch(EVENT_DISPATCH_LIMIT);
}
static int fsm_service_task(void)
{
    return AppFsm_Service();
}
static int health_service_task(void)
{
    return AppHealth_Service();
}
static int startup_service_task(void)
{
    App_State_t state;
    int ret;
    ret = AppFsm_GetState(&state);
    if (ret != ERR_OK) return ret;
    if ((state == APP_STATE_BOOT) && G_runtime_system_ready) {
        G_runtime_system_ready = false;
    }
    if (G_runtime_system_ready) return ERR_OK;
    ret = Imu_SelfTest();
    if (ret == ERR_BUSY) return ERR_OK;
    if (ret != ERR_OK) {
        (void)Event_PublishValue(EVENT_SELF_TEST_FAILED, (uint32_t)(-ret));
        return ret;
    }
    ret = LineSensor_SelfTest();
    if (ret == ERR_BUSY) return ERR_OK;
    if (ret != ERR_OK) {
        (void)Event_PublishValue(EVENT_SELF_TEST_FAILED, (uint32_t)(-ret));
        return ret;
    }
    ret = Attitude_SelfTest();
    if (ret != ERR_OK) return ret;
    ret = Event_PublishValue(EVENT_SYSTEM_READY, 0U);
    if (ret == ERR_OK) G_runtime_system_ready = true;
    return ret;
}
static int uart_service_task(void)
{
    int ret = BSP_UART_Service();
    if (ret != ERR_OK) return ret;
    return AppHealth_Heartbeat(APP_HEALTH_COMPONENT_UART);
}
static int update_attitude(void)
{
    const float k_seconds_per_ms = 0.001f;
    Attitude_Sample_t sample;

    sample.accel_mg.x = G_runtime_accel.x;
    sample.accel_mg.y = G_runtime_accel.y;
    sample.accel_mg.z = G_runtime_accel.z;
    sample.gyro_dps.x = G_runtime_gyro.x;
    sample.gyro_dps.y = G_runtime_gyro.y;
    sample.gyro_dps.z = G_runtime_gyro.z;
    sample.temperature_c = G_runtime_temperature_c;
    sample.dt_s = (float)ATTITUDE_UPDATE_PERIOD_MS * k_seconds_per_ms;
    return Attitude_Update(&sample);
}
static int imu_service_task(void)
{
    int ret = Imu_Service();
    if ((ret != ERR_OK) && (ret != ERR_BUSY)) return ret;
    return ERR_OK;
}
static int imu_read_task(void)
{
    Imu_Sample_t sample;
    int ret = Imu_GetSample(&sample);
    if (ret == ERR_BUSY) return ERR_OK;
    if (ret != ERR_OK) return ret;
    if (sample.sequence == G_runtime_imu_sequence) return ERR_OK;
    G_runtime_accel = sample.accel_mg;
    G_runtime_gyro = sample.gyro_dps;
    if (!sample.temperature_valid) return AppHealth_Heartbeat(APP_HEALTH_COMPONENT_IMU);
    G_runtime_temperature_c = sample.temperature_c;
    G_runtime_imu_sequence = sample.sequence;
    ret = update_attitude();
    if (ret != ERR_OK) return ret;
    ret = AppSnapshot_UpdateImu(&G_runtime_accel, &G_runtime_gyro,
                                G_runtime_temperature_c);
    if (ret != ERR_OK) return ret;
    return AppHealth_Heartbeat(APP_HEALTH_COMPONENT_IMU);
}
#if APP_IMU_UART_TELEMETRY_ENABLED
static int imu_debug_task(void)
{
    return AppTelemetry_SendAttitude(&G_runtime_accel, &G_runtime_gyro,
                                     G_runtime_temperature_c);
}
#endif
static int imu_temperature_task(void)
{
    int ret = Imu_RequestTemperature();

    if (ret == ERR_BUSY) return ERR_OK;
    return ret;
}
static int degrade_oled(int error_code)
{
    if (error_code == ERR_OK) return ERR_PARAM;
    if (!G_runtime_oled_degraded) {
        G_runtime_oled_degraded = true;
        (void)Debug_Log(LOG_ERROR, "OLED", "Display degraded, err=%d",
                        error_code);
    }
    return ERR_OK;
}
static int oled_service_task(void)
{
    int ret;

    if (G_runtime_oled_degraded) return ERR_OK;
    ret = Oled_Service();
    return (ret == ERR_OK) ? ERR_OK : degrade_oled(ret);
}
static int map_line_status(LineSensor_Status_t status,
                           Oled_LineStatus_t *display_status)
{
    if (display_status == NULL) return ERR_PARAM;
    switch (status) {
        case LINE_SENSOR_STATUS_CALIBRATION_INVALID:
            *display_status = OLED_LINE_STATUS_CALIBRATION_INVALID; break;
        case LINE_SENSOR_STATUS_VALID:
            *display_status = OLED_LINE_STATUS_VALID; break;
        case LINE_SENSOR_STATUS_LOST:
            *display_status = OLED_LINE_STATUS_LOST; break;
        case LINE_SENSOR_STATUS_WIDE_LINE:
            *display_status = OLED_LINE_STATUS_WIDE_LINE; break;
        case LINE_SENSOR_STATUS_STALE:
            *display_status = OLED_LINE_STATUS_STALE; break;
        case LINE_SENSOR_STATUS_HARDWARE_FAULT:
            *display_status = OLED_LINE_STATUS_HARDWARE_FAULT; break;
        default:
            return ERR_RANGE;
    }
    return ERR_OK;
}
static int fill_display_line(Oled_SensorData_t *display_data)
{
    LineSensor_Data_t line_data;
    uint8_t channel;
    int ret;

    if (display_data == NULL) return ERR_PARAM;
    ret = LineSensor_GetData(&line_data);
    if (ret != ERR_OK) return ret;
    for (channel = 0U; channel < LINE_SENSOR_CHANNEL_COUNT; channel++) {
        display_data->line_raw[channel] = line_data.raw[channel];
    }
    display_data->line_sequence = line_data.sequence;
    display_data->line_position_0p1_mm = line_data.position_0p1_mm;
    display_data->line_mask = line_data.digital_mask;
    return map_line_status(line_data.status, &display_data->line_status);
}
static int oled_display_task(void)
{
    Oled_SensorData_t display_data = {0};
    int ret;

    if (G_runtime_oled_degraded) return ERR_OK;
    display_data.gyro_x_dps = G_runtime_gyro.x;
    display_data.gyro_y_dps = G_runtime_gyro.y;
    display_data.gyro_z_dps = G_runtime_gyro.z;
    ret = fill_display_line(&display_data);
    if (ret == ERR_BUSY) return ERR_OK;
    if (ret != ERR_OK) return ret;
    ret = Oled_ShowSensorData(&display_data);
    if (ret == ERR_BUSY) return ERR_OK;
    return (ret == ERR_OK) ? ERR_OK : degrade_oled(ret);
}
#if APP_CAN_ENABLED
static int can_service_task(void)
{
    static bool bus_off_reported;
    BSP_CAN_Status_t status;
    int ret = BSP_CAN_Service();

    if ((ret != ERR_OK) && (ret != ERR_BUSY)) return ret;
    ret = BSP_CAN_GetStatus(&status);
    if (ret != ERR_OK) return ret;
    if (status.bus_off) {
        if (!bus_off_reported) {
            (void)Event_PublishValue(EVENT_COMM_LOST,
                                     APP_HEALTH_COMPONENT_CAN);
            bus_off_reported = true;
        }
        return ERR_OK;
    }
    bus_off_reported = false;
    return AppHealth_Heartbeat(APP_HEALTH_COMPONENT_CAN);
}
#endif
static int line_sensor_service_task(void)
{
    LineSensor_Data_t line_data;
    int ret = LineSensor_Service();

    if ((ret != ERR_OK) && (ret != ERR_BUSY)) return ret;
    ret = LineSensor_GetData(&line_data);
    if (ret == ERR_BUSY) return ERR_OK;
    if (ret != ERR_OK) return ret;
    ret = AppSnapshot_UpdateLine(&line_data);
    if (ret != ERR_OK) return ret;
    return AppHealth_Heartbeat(APP_HEALTH_COMPONENT_LINE_SENSOR);
}
#if LINE_SENSOR_BOOT_CALIBRATION_TARGET != 0U
static int report_calibration(const LineSensor_Calibration_t *calibration)
{
    const uint16_t *values;
    uint8_t index;
    int ret;

    if (calibration == NULL) return ERR_PARAM;
#if LINE_SENSOR_BOOT_CALIBRATION_TARGET == 1U
    values = calibration->background;
#else
    values = calibration->line;
#endif
    index = G_runtime_calibration_report_step;
    if (index >= LINE_SENSOR_CHANNEL_COUNT) return ERR_OK;
    ret = Debug_Printf("CAL%u=%u", (unsigned int)index + 1U,
                       (unsigned int)values[index]);
    if (ret == ERR_OK) G_runtime_calibration_report_step++;
    return ret;
}
#endif
static int line_sensor_report_task(void)
{
    int ret;

    if (!G_runtime_line_reported) {
        ret = LineSensor_SelfTest();
        if (ret == ERR_BUSY) return ERR_OK;
        if (ret != ERR_OK) return ret;
        ret = Debug_Printf("LINE OK");
        if (ret == ERR_OK) G_runtime_line_reported = true;
        return ret;
    }
#if LINE_SENSOR_BOOT_CALIBRATION_TARGET != 0U
    {
        LineSensor_Calibration_t calibration;
        LineSensor_CalibrationState_t state;
        uint16_t sample_count;
        ret = LineSensor_GetCalibrationState(&state, &sample_count);
        if (ret != ERR_OK) return ret;
        (void)sample_count;
        if ((state == LINE_SENSOR_CAL_STATE_COLLECTING_BACKGROUND) ||
            (state == LINE_SENSOR_CAL_STATE_COLLECTING_LINE)) return ERR_OK;
        if (state == LINE_SENSOR_CAL_STATE_FAULT) return ERR_FAULT;
        ret = LineSensor_GetCalibration(&calibration);
        if (ret != ERR_OK) return ret;
        return report_calibration(&calibration);
    }
#else
    return ERR_OK;
#endif
}
static int strategy_task(void)
{
    App_Snapshot_t snapshot;
    App_Command_t command;
    bool operational;
    int ret = AppFsm_IsOperational(&operational);

    if (ret != ERR_OK) return ret;
    if (!operational) return AppCommand_ForceSafe();
    ret = AppSnapshot_Get(&snapshot);
    if (ret != ERR_OK) return ret;
    ret = AppStrategy_Step(&snapshot, &command);
    if (ret != ERR_OK) {
        (void)Event_PublishValue(EVENT_STRATEGY_FAULT, (uint32_t)(-ret));
        return ret;
    }
    return AppCommand_Submit(&command);
}
static int initialize_line_sensor(void)
{
    int ret = BSP_LineSensor_Init();

    if (ret != ERR_OK) return ret;
    ret = LineSensor_Init();
    if (ret != ERR_OK) return ret;
#if LINE_SENSOR_BOOT_CALIBRATION_TARGET == 1U
    ret = LineSensor_StartCalibration(LINE_SENSOR_CALIBRATION_BACKGROUND);
#elif LINE_SENSOR_BOOT_CALIBRATION_TARGET == 2U
    ret = LineSensor_StartCalibration(LINE_SENSOR_CALIBRATION_LINE);
#elif LINE_SENSOR_BOOT_CALIBRATION_TARGET != 0U
#error "LINE_SENSOR_BOOT_CALIBRATION_TARGET must be 0, 1, or 2"
#endif
    return ret;
}
static int initialize_hardware_modules(void)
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
#endif
    ret = initialize_line_sensor();
    if (ret != ERR_OK) return ret;
    ret = Imu_Init();
    if (ret != ERR_OK) return ret;
    ret = Attitude_Init();
    if (ret != ERR_OK) return ret;
    ret = Oled_Init();
    if (ret != ERR_OK) return degrade_oled(ret);
    return ERR_OK;
}
static int initialize_app_services(void)
{
    int ret = Event_Init();

    if (ret != ERR_OK) return ret;
    ret = AppSnapshot_Init();
    if (ret != ERR_OK) return ret;
    ret = AppCommand_Init();
    if (ret != ERR_OK) return ret;
    ret = AppStrategy_Init();
    if (ret != ERR_OK) return ret;
    ret = AppFsm_Init();
    if (ret != ERR_OK) return ret;
    return AppHealth_Init();
}
static const AppTask_Config_t k_runtime_tasks[] = {
    {"Event", event_dispatch_task, 1U, 0U, 60U,
     APP_TASK_CRITICALITY_HARD, APP_TASK_FAILURE_LATCH_FAULT},
    {"FSM", fsm_service_task, 5U, 2U, 60U,
     APP_TASK_CRITICALITY_HARD, APP_TASK_FAILURE_LATCH_FAULT},
    {"Startup", startup_service_task, 1U, 0U, 60U,
     APP_TASK_CRITICALITY_HARD, APP_TASK_FAILURE_LATCH_FAULT},
    {"Health", health_service_task, APP_HEALTH_SERVICE_PERIOD_MS, 4U, 80U,
     APP_TASK_CRITICALITY_HARD, APP_TASK_FAILURE_LATCH_FAULT},
    {"UART", uart_service_task, 1U, 0U, 30U,
     APP_TASK_CRITICALITY_DIAGNOSTIC, APP_TASK_FAILURE_CONTINUE},
    {"IMU_Service", imu_service_task, 1U, 0U, 80U,
     APP_TASK_CRITICALITY_CONTROL_COMM, APP_TASK_FAILURE_SAFE_STOP},
    {"IMU", imu_read_task, ATTITUDE_UPDATE_PERIOD_MS, 1U, 650U,
     APP_TASK_CRITICALITY_CONTROL, APP_TASK_FAILURE_SAFE_STOP},
#if APP_IMU_UART_TELEMETRY_ENABLED
    {"IMU_Debug", imu_debug_task, APP_IMU_UART_TELEMETRY_PERIOD_MS, 35U, 100U,
     APP_TASK_CRITICALITY_DIAGNOSTIC, APP_TASK_FAILURE_CONTINUE},
#endif
    {"IMU_Temp", imu_temperature_task, ATTITUDE_TEMPERATURE_PERIOD_MS, 500U,
     150U, APP_TASK_CRITICALITY_SERVICE, APP_TASK_FAILURE_CONTINUE},
    {"OLED_Service", oled_service_task, OLED_SERVICE_PERIOD_MS, 0U, 60U,
     APP_TASK_CRITICALITY_SERVICE, APP_TASK_FAILURE_DEGRADE},
    {"OLED_Display", oled_display_task, OLED_REFRESH_PERIOD_MS, 24U, 650U,
     APP_TASK_CRITICALITY_DIAGNOSTIC, APP_TASK_FAILURE_DEGRADE},
#if APP_CAN_ENABLED
    {"CAN", can_service_task, CAN_SERVICE_PERIOD_MS, 0U, 120U,
     APP_TASK_CRITICALITY_CONTROL_COMM, APP_TASK_FAILURE_DEGRADE},
#endif
    {"Line", line_sensor_service_task, 2U, 0U, 100U,
     APP_TASK_CRITICALITY_CONTROL, APP_TASK_FAILURE_SAFE_STOP},
    {"LineReport", line_sensor_report_task,
     LINE_SENSOR_CALIBRATION_REPORT_PERIOD_MS, 5U, 100U,
     APP_TASK_CRITICALITY_DIAGNOSTIC, APP_TASK_FAILURE_CONTINUE},
    {"Strategy", strategy_task, 5U, 3U, 100U,
     APP_TASK_CRITICALITY_CONTROL, APP_TASK_FAILURE_SAFE_STOP},
};
static int initialize_scheduler(void)
{
    uint8_t index;
    int ret = AppScheduler_Init();

    if (ret != ERR_OK) return ret;
    for (index = 0U;
         index < (uint8_t)(sizeof(k_runtime_tasks) / sizeof(k_runtime_tasks[0]));
         index++) {
        ret = AppScheduler_Register(&k_runtime_tasks[index]);
        if (ret != ERR_OK) return ret;
    }
    return ERR_OK;
}
int AppRuntime_Init(void)
{
    int ret;

    if (G_runtime_initialized) return ERR_BUSY;
    G_runtime_oled_degraded = false;
    G_runtime_line_reported = false;
    G_runtime_system_ready = false;
    G_runtime_imu_sequence = 0U;
#if LINE_SENSOR_BOOT_CALIBRATION_TARGET != 0U
    G_runtime_calibration_report_step = 0U;
#endif
    ret = initialize_app_services();
    if (ret != ERR_OK) return ret;
    ret = initialize_hardware_modules();
    if (ret != ERR_OK) return ret;
    ret = initialize_scheduler();
    if (ret != ERR_OK) return ret;
    G_runtime_initialized = true;
    return Debug_Log(LOG_INFO, "SYS", "Cooperative runtime started");
}
int AppRuntime_DeInit(void)
{
    if (!G_runtime_initialized) return ERR_NOT_INIT;
    (void)AppCommand_ForceSafe();
    (void)AppHealth_DeInit();
    (void)Oled_DeInit();
    (void)Attitude_DeInit();
    (void)Imu_DeInit();
    (void)LineSensor_DeInit();
    (void)BSP_LineSensor_DeInit();
    (void)BSP_I2C_DeInit();
    (void)BSP_UART_DeInit();
    (void)BSP_SPI_DeInit();
    G_runtime_initialized = false;
    return ERR_OK;
}
int AppRuntime_SelfTest(void)
{
    int ret;

    if (!G_runtime_initialized) return ERR_NOT_INIT;
    ret = AppFsm_SelfTest();
    if (ret != ERR_OK) return ret;
    ret = AppHealth_SelfTest();
    if (ret != ERR_OK) return ret;
    ret = AppSnapshot_SelfTest();
    if (ret != ERR_OK) return ret;
    ret = AppCommand_SelfTest();
    if (ret != ERR_OK) return ret;
    return AppStrategy_SelfTest();
}
int AppRuntime_RunOnce(void)
{
    bool safe_stop;
    bool fault_latched;
    int ret;
    int safety_ret;

    if (!G_runtime_initialized) return ERR_NOT_INIT;
    ret = AppScheduler_Run();
    safety_ret = AppScheduler_GetSafetyState(&safe_stop, &fault_latched);
    if (safety_ret != ERR_OK) return safety_ret;
    if ((ret != ERR_TIMING) && (!safe_stop) && (!fault_latched)) {
        (void)AppHealth_Heartbeat(APP_HEALTH_COMPONENT_SCHEDULER);
    }
    if (safe_stop) {
        (void)Event_PublishValue(EVENT_EMERGENCY_STOP,
                                 fault_latched ? 1U : 0U);
        (void)AppCommand_ForceSafe();
        if (!fault_latched) (void)AppScheduler_ClearSafetyRequest();
    }
    return ret;
}
#endif
