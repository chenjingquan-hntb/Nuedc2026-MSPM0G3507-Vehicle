/**
 * @file    bsp_line_sensor.h
 * @brief   感为无 MCU 八路灰度传感器采样 BSP
 * @version 1.0
 * @date    2026-07-14
 *
 * @依赖层:   DriverLib (ADC0, TIMG0, GPIO)
 * @被依赖层: Module (line_sensor)
 * @硬件资源: PA25/ADC0.A2, PA31/PA28/PB1, TIMG0
 *
 * @note     原始帧顺序固定为 CH1 至 CH8，CH1 位于车辆左侧。
 * @warning  EN 由传感器内部下拉保持使能，ERR 未连接。
 */

#ifndef BSP_LINE_SENSOR_H
#define BSP_LINE_SENSOR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_LINE_SENSOR_CHANNEL_COUNT  8U

#define BSP_LINE_SENSOR_FAULT_ADC_OVERFLOW   (1UL << 0)
#define BSP_LINE_SENSOR_FAULT_TRIG_OVERFLOW  (1UL << 1)

typedef struct {
    uint16_t raw[BSP_LINE_SENSOR_CHANNEL_COUNT];
    uint32_t sequence;
    uint32_t fault_flags;
} BSP_LineSensor_Frame_t;

/**
 * @brief   初始化八路扫描状态并启动 4 kHz 硬件触发
 * @retval  ERR_OK: 成功
 * @retval  ERR_BUSY: 已初始化
 */
int BSP_LineSensor_Init(void);

/**
 * @brief   停止扫描并把复用地址恢复为 CH1
 * @retval  ERR_OK: 成功
 * @retval  ERR_NOT_INIT: 尚未初始化
 */
int BSP_LineSensor_DeInit(void);

/**
 * @brief   检查定时器运行状态和完整帧推进状态
 * @retval  ERR_OK: 已产生完整帧
 * @retval  ERR_BUSY: 扫描已运行但首帧尚未完成
 * @retval  ERR_NOT_INIT: 尚未初始化
 * @retval  ERR_FAULT: 定时器未运行
 */
int BSP_LineSensor_SelfTest(void);

/**
 * @brief   原子读取最近完成的八路原始帧
 * @param   frame: [out] 原始帧
 * @retval  ERR_OK: 成功
 * @retval  ERR_PARAM: frame 为 NULL
 * @retval  ERR_NOT_INIT: 尚未初始化
 * @retval  ERR_BUSY: 首帧尚未完成
 */
int BSP_LineSensor_GetFrame(BSP_LineSensor_Frame_t *frame);

/**
 * @brief   处理 ADC 结果中断并推进下一通道
 * @note    仅由 isr.c 的 ADC 中断入口调用。
 */
void BSP_LineSensor_IRQHandler(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_LINE_SENSOR_H */
