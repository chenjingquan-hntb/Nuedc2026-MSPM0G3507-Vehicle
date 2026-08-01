/**
 * @file    line_follower.h
 * @brief   循线串级控制与终点检测模块 (外环位置PD + 内环速度PID)
 * @version 1.0
 * @date    2026-07-30
 *
 * @依赖层:   Module (line_sensor), BSP (bsp_motor)
 * @被依赖层: App (app_racer)
 *
 * @note     外环: EMA滤波 → 位置PD控制器(PosKP/PosKD) → steer_cmd
 * @note     内环: 速度PID (SpdKP/SpdKI/SpdKD, 存储×10) → 差速 → 电机
 */

#ifndef LINE_FOLLOWER_H
#define LINE_FOLLOWER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    LINE_FOLLOWER_STOPPED  = 0,
    LINE_FOLLOWER_STARTUP,
    LINE_FOLLOWER_FOLLOWING,
    LINE_FOLLOWER_FINISHED,
    LINE_FOLLOWER_LOST,
} LineFollower_State_t;

/**
 * @brief   初始化控制参数和状态
 * @retval  ERR_OK: 成功
 * @retval  ERR_BUSY: 已初始化
 */
int LineFollower_Init(void);

/**
 * @brief   处理一帧循线控制 (读取传感器 → PD 计算 → 电机输出)
 * @retval  ERR_OK: 正常
 * @retval  ERR_BUSY: 传感器首帧尚未就绪
 * @retval  ERR_STRATEGY: 已停车或丢线
 */
int LineFollower_Service(void);

/**
 * @brief   紧急停车 (短接刹车)
 * @retval  ERR_OK: 成功
 * @retval  ERR_NOT_INIT: 尚未初始化
 */
int LineFollower_Stop(void);

/**
 * @brief   获取当前状态
 * @param   state: [out] 当前状态
 * @retval  ERR_OK: 成功
 * @retval  ERR_PARAM: state 为 NULL
 */
int LineFollower_GetState(LineFollower_State_t *state);

/**
 * @brief   获取比赛正计时 (发车起累计，到达终点后冻结)
 * @param   elapsed_ms: [out] 已用毫秒数
 * @retval  ERR_OK: 成功
 * @retval  ERR_PARAM: elapsed_ms 为 NULL
 * @retval  ERR_NOT_INIT: 已停止
 */
int LineFollower_GetRaceTimer(uint32_t *elapsed_ms);

#ifdef __cplusplus
}
#endif

#endif /* LINE_FOLLOWER_H */
