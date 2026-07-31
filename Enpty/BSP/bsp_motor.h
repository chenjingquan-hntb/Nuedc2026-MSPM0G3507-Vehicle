/**
 * @file    bsp_motor.h
 * @brief   TB6612 双路 H 桥电机驱动 BSP
 * @version 1.0
 * @date    2026-07-30
 *
 * @依赖层:   DriverLib (PWM, GPIO)
 * @被依赖层: Module (line_follower)
 * @硬件资源: TIMA0 CCP2(PB12), CCP3(PB13), PB17-PB20
 *
 * @note     speed 参数范围 -1000..1000, 负值反转, 0 惰行
 */

#ifndef BSP_MOTOR_H
#define BSP_MOTOR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_MOTOR_MAX_SPEED  1000

typedef enum {
    BSP_MOTOR_A = 0,  /**< 左电机 (TB6612 A 路, CCP2/PB12) */
    BSP_MOTOR_B = 1,  /**< 右电机 (TB6612 B 路, CCP3/PB13) */
} BSP_Motor_Channel_t;

/**
 * @brief   初始化 PWM 和方向控制 GPIO，启动 PWM 输出
 * @retval  ERR_OK: 成功
 * @retval  ERR_BUSY: 已初始化
 */
int BSP_Motor_Init(void);

/**
 * @brief   停止 PWM 输出并释放方向引脚
 * @retval  ERR_OK: 成功
 * @retval  ERR_NOT_INIT: 尚未初始化
 */
int BSP_Motor_DeInit(void);

/**
 * @brief   设置单路电机转速和方向
 * @param   channel: 电机通道 (MOTOR_A / MOTOR_B)
 * @param   speed: 转速 -1000..1000 (正=前进, 负=后退, 0=惰行)
 * @retval  ERR_OK: 成功
 * @retval  ERR_PARAM: channel 非法
 * @retval  ERR_RANGE: speed 越界（会被钳位）
 * @retval  ERR_NOT_INIT: 尚未初始化
 */
int BSP_Motor_SetSpeed(BSP_Motor_Channel_t channel, int16_t speed);

/**
 * @brief   单路短接刹车
 * @param   channel: 电机通道
 * @retval  ERR_OK: 成功
 * @retval  ERR_NOT_INIT: 尚未初始化
 */
int BSP_Motor_Brake(BSP_Motor_Channel_t channel);

/**
 * @brief   两路同时惰行滑行
 * @retval  ERR_OK: 成功
 * @retval  ERR_NOT_INIT: 尚未初始化
 */
int BSP_Motor_Coast(void);

#ifdef __cplusplus
}
#endif

#endif /* BSP_MOTOR_H */
