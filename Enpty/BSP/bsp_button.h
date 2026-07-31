/**
 * @file    bsp_button.h
 * @brief   四路按键消抖与边沿检测 BSP
 * @version 1.0
 * @date    2026-07-30
 *
 * @依赖层:   DriverLib (GPIO)
 * @被依赖层: Module (menu)
 * @硬件资源: PB5(UP), PB10(DOWN), PB23(ENTER), PB11(EXIT)
 *
 * @note     按键按下为低电平（接地），内部上拉，20ms 消抖。
 */

#ifndef BSP_BUTTON_H
#define BSP_BUTTON_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BSP_BUTTON_UP    = 0,
    BSP_BUTTON_DOWN  = 1,
    BSP_BUTTON_ENTER = 2,
    BSP_BUTTON_EXIT  = 3,
    BSP_BUTTON_COUNT = 4,
} BSP_Button_t;

typedef enum {
    BSP_BUTTON_EVENT_NONE   = 0,
    BSP_BUTTON_EVENT_PRESS  = 1,
} BSP_Button_Event_t;

/**
 * @brief   初始化四路按键 GPIO
 * @retval  ERR_OK: 成功
 * @retval  ERR_BUSY: 已初始化
 */
int BSP_Button_Init(void);

/**
 * @brief   轮询所有按键状态并消抖
 * @retval  ERR_OK: 成功
 * @note    每 5~10ms 调用一次
 */
int BSP_Button_Service(void);

/**
 * @brief   读取按键的按下事件（读取后自动清除）
 * @param   button: 按键编号
 * @retval  BSP_BUTTON_EVENT_PRESS: 检测到一次按下
 * @retval  BSP_BUTTON_EVENT_NONE: 无事件
 */
BSP_Button_Event_t BSP_Button_GetEvent(BSP_Button_t button);

#ifdef __cplusplus
}
#endif

#endif /* BSP_BUTTON_H */
