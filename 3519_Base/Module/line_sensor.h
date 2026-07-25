/**
 * @file    line_sensor.h
 * @brief   八路灰度标定、判线与位置解算模块
 * @version 1.0
 * @date    2026-07-14
 *
 * @依赖层:   BSP (bsp_line_sensor)
 * @被依赖层: App
 *
 * @note     CH1 为车辆左侧，白底归一化为 0，黑线归一化为 1000。
 */

#ifndef LINE_SENSOR_H
#define LINE_SENSOR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LINE_SENSOR_CHANNEL_COUNT  8U

typedef enum {
    LINE_SENSOR_STATUS_CALIBRATION_INVALID = 0,
    LINE_SENSOR_STATUS_VALID,
    LINE_SENSOR_STATUS_LOST,
    LINE_SENSOR_STATUS_WIDE_LINE,
    LINE_SENSOR_STATUS_STALE,
    LINE_SENSOR_STATUS_HARDWARE_FAULT,
} LineSensor_Status_t;

typedef enum {
    LINE_SENSOR_CALIBRATION_BACKGROUND = 0,
    LINE_SENSOR_CALIBRATION_LINE,
} LineSensor_CalibrationTarget_t;

typedef enum {
    LINE_SENSOR_CAL_STATE_IDLE = 0,
    LINE_SENSOR_CAL_STATE_COLLECTING_BACKGROUND,
    LINE_SENSOR_CAL_STATE_COLLECTING_LINE,
    LINE_SENSOR_CAL_STATE_BACKGROUND_READY,
    LINE_SENSOR_CAL_STATE_LINE_READY,
    LINE_SENSOR_CAL_STATE_READY,
    LINE_SENSOR_CAL_STATE_FAULT,
} LineSensor_CalibrationState_t;

typedef struct {
    uint16_t background[LINE_SENSOR_CHANNEL_COUNT];
    uint16_t line[LINE_SENSOR_CHANNEL_COUNT];
} LineSensor_Calibration_t;

typedef struct {
    uint16_t raw[LINE_SENSOR_CHANNEL_COUNT];
    uint16_t normalized[LINE_SENSOR_CHANNEL_COUNT];
    uint32_t sequence;       /**< 序号按 uint32_t 模运算，回绕到 0 合法。 */
    uint32_t dropped_frames; /**< 累计漏读帧数，达到 UINT32_MAX 后饱和。 */
    int16_t position_0p1_mm;
    uint8_t digital_mask;
    uint8_t active_count;
    float normalized_error;
    float filtered_error;
    float confidence;
    LineSensor_Status_t status;
} LineSensor_Data_t;

/**
 * @brief   初始化模块状态和可选编译期标定。
 * @retval  ERR_OK: 初始化成功。
 * @retval  ERR_BUSY: 模块已初始化。
 * @retval  ERR_RANGE: 编译期标定参数无效且状态已回滚。
 */
int LineSensor_Init(void);

/**
 * @brief   清理模块状态。
 * @retval  ERR_OK: 清理成功。
 * @retval  ERR_NOT_INIT: 模块尚未初始化。
 */
int LineSensor_DeInit(void);

/**
 * @brief   检查 BSP 扫描和最近处理状态。
 * @retval  ERR_OK: 扫描已产生首帧且无硬件故障。
 * @retval  ERR_BUSY: 首帧尚未完成。
 * @retval  ERR_FAULT: 最近帧包含硬件故障。
 */
int LineSensor_SelfTest(void);

/**
 * @brief   拉取并处理最近完整原始帧。
 * @retval  ERR_OK: 新帧处理成功。
 * @retval  ERR_BUSY: 尚无新帧或正在采集标定面。
 * @retval  ERR_TIMEOUT: 首帧或后续帧超过服务次数限制。
 * @retval  ERR_FAULT: 帧包含硬件故障。
 */
int LineSensor_Service(void);

/**
 * @brief   获取最近处理结果。
 * @param   data: [out] 最近数据快照。
 * @retval  ERR_OK: 成功。
 * @retval  ERR_PARAM: data 为 NULL。
 * @retval  ERR_BUSY: 尚未处理首帧。
 */
int LineSensor_GetData(LineSensor_Data_t *data);

/**
 * @brief   启动白底或黑线表面的非阻塞标定采集。
 * @param   target: 本次采集的表面类型。
 * @retval  ERR_OK: 采集已启动。
 * @retval  ERR_PARAM: target 无效。
 * @retval  ERR_BUSY: 另一标定采集正在进行。
 */
int LineSensor_StartCalibration(LineSensor_CalibrationTarget_t target);

/**
 * @brief   获取标定状态和已采集帧数。
 * @param   state: [out] 当前标定状态。
 * @param   sample_count: [out] 当前表面已采集帧数。
 * @retval  ERR_OK: 成功。
 * @retval  ERR_PARAM: 输出指针为 NULL。
 */
int LineSensor_GetCalibrationState(LineSensor_CalibrationState_t *state,
                                   uint16_t *sample_count);

/**
 * @brief   设置经过审核的八路标定参数。
 * @param   calibration: 完整双表面标定参数。
 * @retval  ERR_OK: 参数有效并已应用。
 * @retval  ERR_RANGE: 任一通道范围或跨度无效。
 */
int LineSensor_SetCalibration(const LineSensor_Calibration_t *calibration);

/**
 * @brief   获取已经完成的单面或双面标定参数。
 * @param   calibration: [out] 当前 RAM 标定参数。
 * @retval  ERR_OK: 至少一个表面已采集完成。
 * @retval  ERR_BUSY: 尚无完成的表面标定。
 */
int LineSensor_GetCalibration(LineSensor_Calibration_t *calibration);

/**
 * @brief   处理指定原始帧，供测试和离线数据回放使用
 * @param   raw: CH1 至 CH8 原始值
 * @param   sequence: 单调递增帧序号
 * @retval  ERR_OK: 帧处理成功。
 * @retval  ERR_RANGE: 原始值或序号无效。
 * @note    供测试和离线回放使用，不访问 BSP。
 */
int LineSensor_ProcessRaw(const uint16_t raw[LINE_SENSOR_CHANNEL_COUNT],
                          uint32_t sequence);

#ifdef __cplusplus
}
#endif

#endif /* LINE_SENSOR_H */
