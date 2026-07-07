/**
 * @file    bsp_spi.h
 * @brief   SPI 板级支持包 — 封装 SPI1 和 BMI088 双 CS 控制
 * @version 1.0
 * @date    2026-07-07
 *
 * @依赖层:   HAL (DL_SPI, DL_GPIO)
 * @被依赖层: Module (imu)
 * @硬件资源: SPI1 (PB7=MISO, PB8=MOSI, PB9=SCLK), GPIO PB6/PB27 (CS)
 *
 * @note     SPI 已由 SysConfig 初始化为 Controller Mode 0, 8 MHz, 8-bit
 * @note     CS 引脚由软件 GPIO 控制，BSP_SPI_Init() 确保初始状态为释放(高)
 * @warning  本模块不与 RTOS 互斥锁耦合 — 上层 Module 保证单线程访问
 */

#ifndef BSP_SPI_H
#define BSP_SPI_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ================================================================
 *  生命周期
 * ================================================================ */

/**
 * @brief   初始化 SPI 硬件抽象层
 * @retval  ERR_OK: 成功
 * @retval  ERR_FAULT: SPI 外设异常
 * @note    CS 引脚初始化为释放状态 (高电平)
 * @note    SPI1 外设已由 SYSCFG_DL_init() 初始化，此处做二次确认
 */
int BSP_SPI_Init(void);

/**
 * @brief   反初始化 — 释放 SPI 资源，CS 拉高
 * @retval  ERR_OK: 成功
 */
int BSP_SPI_DeInit(void);

/**
 * @brief   自检 — 验证 CS GPIO 输出功能正常
 * @retval  ERR_OK: 自检通过
 * @note    仅验证 GPIO 翻转能力，不验证 SPI 通信 (由 IMU 层 CHIP_ID 验证)
 */
int BSP_SPI_SelfTest(void);

/* ================================================================
 *  片选控制
 * ================================================================ */

/**
 * @brief   使能加速度计片选 (CSB1 = LOW)
 * @retval  ERR_OK: 成功
 */
int BSP_SPI_CS_Accel_Enable(void);

/**
 * @brief   释放加速度计片选 (CSB1 = HIGH)
 * @retval  ERR_OK: 成功
 */
int BSP_SPI_CS_Accel_Disable(void);

/**
 * @brief   使能陀螺仪片选 (CSB2 = LOW)
 * @retval  ERR_OK: 成功
 */
int BSP_SPI_CS_Gyro_Enable(void);

/**
 * @brief   释放陀螺仪片选 (CSB2 = HIGH)
 * @retval  ERR_OK: 成功
 */
int BSP_SPI_CS_Gyro_Disable(void);

/* ================================================================
 *  SPI 数据传输
 * ================================================================ */

/**
 * @brief   SPI 阻塞式单字节收发
 * @param   tx_data: 待发送字节 (通常为寄存器地址 | RW 位)
 * @param   rx_data: [out] 接收到的字节 (可为 NULL，丢弃接收数据)
 * @retval  ERR_OK: 传输成功
 * @note    对应 DL_SPI_transmit8/ReceiveData8，同步全双工
 */
int BSP_SPI_Transfer(uint8_t tx_data, uint8_t *rx_data);

/**
 * @brief   SPI 阻塞式连续写（仅发送，忽略接收）
 * @param   buf: 发送缓冲区
 * @param   len: 发送字节数
 * @retval  ERR_OK:  成功
 * @retval  ERR_PARAM: buf 为 NULL
 * @note    用于寄存器写操作（命令 + 数据）
 */
int BSP_SPI_WriteBurst(const uint8_t *buf, uint8_t len);

/**
 * @brief   SPI 阻塞式连续读（发送 0xFF，收集接收数据）
 * @param   buf: 接收缓冲区
 * @param   len: 读取字节数
 * @retval  ERR_OK:  成功
 * @retval  ERR_PARAM: buf 为 NULL
 * @note    用于突发读操作，发送全 0xFF 以产生 SCK 时钟
 */
int BSP_SPI_ReadBurst(uint8_t *buf, uint8_t len);

/* ================================================================
 *  HAL 工具封装
 * ================================================================ */

/**
 * @brief   微秒级忙等待延迟
 * @param   cycles: delay_cycles 计数值 (1 cycle ≈ 4 CPU cycles on M0+)
 * @note    封装 tiarmclang 内建 delay_cycles，隔离 Module 层与 HAL 的直接依赖
 */
void BSP_Delay_cycles(uint32_t cycles);

#ifdef __cplusplus
}
#endif

#endif /* BSP_SPI_H */
