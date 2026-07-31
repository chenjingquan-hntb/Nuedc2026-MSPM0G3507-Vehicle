/**
 * @file    line_sensor.h
 * @brief   八路灰度标定、判线与位置解算模块
 * @version 1.1
 * @date    2026-07-14
 *
 * @依赖层:   BSP (bsp_line_sensor)
 * @被依赖层: App
 *
 * @note     CH1 为车辆左侧，白底归一化为 0，黑线归一化为 255。
 *           交互式标定后使用逐通道阈值 (white+black)/2 做二值判定。
 */

#ifndef LINE_SENSOR_H
#define LINE_SENSOR_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LINE_SENSOR_CHANNEL_COUNT       8U
#define LINE_SENSOR_CALIB_SAMPLE_COUNT  128U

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

/** @brief 交互式标定状态机 */
typedef enum {
    LINE_SENSOR_ICAL_STATE_IDLE = 0,
    LINE_SENSOR_ICAL_STATE_AWAIT_WHITE,     /**< 等待用户放白底并按确认 */
    LINE_SENSOR_ICAL_STATE_SAMPLING_WHITE,  /**< 正在采集白底样本 */
    LINE_SENSOR_ICAL_STATE_AWAIT_BLACK,     /**< 等待用户放黑线并按确认 */
    LINE_SENSOR_ICAL_STATE_SAMPLING_BLACK,  /**< 正在采集黑线样本 */
    LINE_SENSOR_ICAL_STATE_DONE,            /**< 标定完成 */
    LINE_SENSOR_ICAL_STATE_FAULT,           /**< 标定失败 */
} LineSensor_InteractiveCalibState_t;

/** @brief 交互式标定结果：逐通道白场均值、黑场均值、判定阈值 */
typedef struct {
    uint16_t white_avg[LINE_SENSOR_CHANNEL_COUNT];
    uint16_t black_avg[LINE_SENSOR_CHANNEL_COUNT];
    uint16_t threshold[LINE_SENSOR_CHANNEL_COUNT];
} LineSensor_InteractiveCalibResult_t;

typedef struct {
    uint16_t raw[LINE_SENSOR_CHANNEL_COUNT];
    uint16_t normalized[LINE_SENSOR_CHANNEL_COUNT]; /**< 0=白底, 255=黑线 */
    uint32_t sequence;
    uint32_t dropped_frames;
    int16_t position_0p1_mm;
    uint8_t digital_mask;
    uint8_t active_count;
    LineSensor_Status_t status;
} LineSensor_Data_t;

/* ---- 现有 API（保持不变） ---- */

int LineSensor_Init(void);
int LineSensor_DeInit(void);
int LineSensor_SelfTest(void);
int LineSensor_Service(void);
int LineSensor_GetData(LineSensor_Data_t *data);
int LineSensor_StartCalibration(LineSensor_CalibrationTarget_t target);
int LineSensor_GetCalibrationState(LineSensor_CalibrationState_t *state,
                                   uint16_t *sample_count);
int LineSensor_SetCalibration(const LineSensor_Calibration_t *calibration);
int LineSensor_GetCalibration(LineSensor_Calibration_t *calibration);
int LineSensor_ProcessRaw(const uint16_t raw[LINE_SENSOR_CHANNEL_COUNT],
                          uint32_t sequence);

/* ---- 交互式标定 API ---- */

/**
 * @brief   启动交互式标定，进入等待白底确认状态。
 * @retval  ERR_OK: 成功进入标定流程。
 * @retval  ERR_BUSY: 标定已在进行或模块未初始化。
 */
int LineSensor_StartInteractiveCalib(void);

/**
 * @brief   获取交互式标定的当前状态。
 * @retval  当前标定状态枚举值。
 */
LineSensor_InteractiveCalibState_t LineSensor_GetInteractiveCalibState(void);

/**
 * @brief   用户在等待状态按下确认，开始采集样本。
 * @retval  ERR_OK: 采样已触发。
 * @retval  ERR_STATE: 当前不在等待确认状态。
 */
int LineSensor_InteractiveCalibConfirm(void);

/**
 * @brief   用户取消当前标定流程。
 * @retval  ERR_OK: 标定已取消并回到 IDLE。
 */
int LineSensor_InteractiveCalibCancel(void);

/**
 * @brief   获取当前采集进度百分比 (0-100)。
 */
uint8_t LineSensor_GetInteractiveCalibProgress(void);

/**
 * @brief   获取标定结果数据。
 * @param   result: [out] 标定结果。
 * @retval  ERR_OK: 结果有效。
 * @retval  ERR_BUSY: 标定尚未完成。
 * @retval  ERR_PARAM: result 为 NULL。
 */
int LineSensor_GetInteractiveCalibResult(
    LineSensor_InteractiveCalibResult_t *result);

/**
 * @brief   检查交互式标定是否已完成且有效。
 * @retval  true:  标定有效，calculate_line_data 使用逐通道阈值。
 * @retval  false: 标定无效，需要先完成交互式标定。
 */
bool LineSensor_IsInteractiveCalibValid(void);

#ifdef __cplusplus
}
#endif

#endif /* LINE_SENSOR_H */
