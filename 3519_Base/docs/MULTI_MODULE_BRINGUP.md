# 多模块协作上板验收

## 固件资源

| 资源 | 用途 | 配置 |
|---|---|---|
| UART0 PA10/PA11 | 调试串口 | 115200 8N1，TX DMA CH0，RX DMA CH1 |
| SPI1 PB7/PB8/PB9 | BMI088 | 8 MHz，RX DMA CH2，TX DMA CH3 |
| PB6/PB27 | BMI088 CS | 加速度计/陀螺仪，软件独占 |
| I2C1 PB2/PB3 | SSD1315 OLED | IRQ FIFO，50 ms 绝对超时 |
| TIMG6 | WCET/微秒时间 | 1 MHz free-running |
| TIMG12 | 调度 tick | 1 ms |
| WWDT0 | 运行健康恢复 | 250 ms，仅 AppHealth 喂狗 |

## 上板前检查

1. BMI088 陀螺仪 CS 使用 PB27。移除 LaunchPad `J7` RGB Green 跳帽，避免板载 LED 争用该引脚。
2. UART backchannel 使用 PA10/PA11。确认 `J21/J22` 保持 `[1:2]`，连接 XDS110 backchannel。
3. 首次联调保持 `APP_CAN_ENABLED=0U`，先验证 IMU、OLED、循迹和 UART；连接 CAN 收发器及终端电阻后再置 `1U`。
4. 循迹标定值默认无效。按实际赛道采集背景和黑线值，再更新 `config_params.h` 中的编译期标定。

## 分阶段验收

1. 启动：确认无连续复位，UART 输出 `Cooperative runtime started`，OLED 完成初始化。
2. IMU：持续转动板卡 5 分钟，姿态与 OLED 数值连续更新；拔掉 BMI088 后主循环仍运行并进入 SAFE_STOP，约 250 ms 后由 WWDT 恢复。
3. 循迹：移动黑线并观察八通道、位置和状态；遮断 ADC/触发后 10 ms 内进入 stale/fault，IMU 与 UART 仍继续服务。
4. OLED：断开 OLED 制造 NACK，显示模块降级，IMU、循迹、FSM 不得停顿；I2C 事务须在 50 ms 内 abort。
5. UART：以高频日志运行 10 分钟，TX ring 满时调用返回 `ERR_BUSY`，不能等待串口发送完成。
6. CAN：启用后注入 bus-off，CAN 状态进入 recovering 并发布通信丢失事件，不能让调度器停止其他任务。
7. 压力测试：全部模块连续运行 30 分钟，检查 `tick_missed == 0`、关键事件无 drop、循迹 `dropped_frames` 不增长、无非预期 reset。

## 时序判定

- 调度窗口预算为 800 us；HARD、CONTROL 和 CONTROL_COMM 先执行，SERVICE/DIAGNOSTIC 可延后。
- SPI、UART、I2C 和 CAN 的周期路径均为启动事务或推进状态，不等待硬件完成。
- `AppHealth` 仅在 IMU、循迹和 scheduler heartbeat 均未过期时喂狗。
- 上板时应读取 `AppScheduler_GetTaskStats()` 的 `max_wcet_us`，确认每项低于任务预算；静态编译不能替代该测量。

## 回滚点

- 关闭赛题策略：保留 `app_strategy.c` 的安全零输出实现。
- 关闭 CAN：设置 `APP_CAN_ENABLED=0U`。
- 关闭车辆状态 telemetry：设置 `APP_VEHICLE_STATUS_TELEMETRY_ENABLED=0U`。
- 若单个非关键模块异常，优先禁用对应 scheduler task，不得绕过健康门控或在主循环无条件喂狗。
