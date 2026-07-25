# 3519_Base 当前软件架构

> 基线日期：2026-07-24
> 目标：MSPM0G3519SPMR，PM/LQFP-64
> 配置真源：`empty.syscfg` 与 `Config/`

## 1. 分层与依赖

```text
main.c
  └── App：状态机、调度、健康、安全策略、数据快照
        ├── Module：IMU/姿态/编码器/线阵/OLED/QD4310/视觉
        │     └── BSP：SPI/I2C/UART/CAN/ADC-QEI/Watchdog
        │           └── DriverLib + SysConfig 生成配置
        └── System：Event/Debug/Tick/Time
```

- 依赖只允许自上而下；Module/App 不直接调用 `DL_xxx`。
- 同层协作优先通过 `Event_Publish` / `Event_Subscribe` 或 App 快照/命令网关。
- `isr.c` 只保留中断入口，耗时工作由 BSP callback 和合作式任务推进。

## 2. 启动顺序

1. `main.c` 调用 `SYSCFG_DL_init()` 初始化 SysConfig 资源。
2. `AppRuntime_Init()` 按依赖顺序初始化 System、BSP、Module 和 App 服务。
3. 状态机从 `BOOT` 进入 `SELF_TEST`，等待 IMU、线阵、双编码器和姿态自检。
4. `EVENT_SYSTEM_READY` 使状态机进入 `STANDBY`；只有明确的 arm/start 事件允许进入运行态。
5. 调度器或健康监测发现硬故障、超时或预算越界时请求安全停止。

## 3. 合作式调度

调度基准为 1 ms。任务按硬实时、控制、通信、服务和诊断关键度执行，并记录 WCET、错过释放、预算超限和故障策略。

| 任务 | 典型周期 | 作用 | 失败策略 |
|---|---:|---|---|
| Event / Startup | 1 ms | 事件派发与启动自检 | 锁存故障 |
| FSM | 5 ms | 安全状态转换 | 锁存故障 |
| Health | 10 ms | 组件心跳与超时 | 锁存故障 |
| UART / IMU service | 1 ms | 推进非阻塞通信 | continue / safe stop |
| IMU + attitude | 2 ms | 读取样本并更新姿态 | safe stop |
| Encoder | 1 ms | 采样 TIMG8/TIMG9 QEI | safe stop |
| Line sensor | 2 ms | 读取八路线阵并更新快照 | safe stop |
| OLED service/display | 1 ms / 100 ms | 推进 I2C 与刷新 DTO | degrade |
| CAN | 1 ms（Profile 启用时） | MCAN 队列与 bus-off 恢复 | degrade |
| Strategy | 5 ms | 从快照生成受控命令 | safe stop |

任务表的最终值以 `App/app_runtime.c` 与 `Config/config_params.h` 为准。

## 4. 数据与控制链路

- BMI088：`bsp_spi` → `imu` → `attitude` → App snapshot/车辆状态 telemetry/OLED。
- 编码器：TIMG8/TIMG9 → `bsp_encoder` → `encoder` →左右更新事件。
- 线阵：ADC + 74HC4051 地址线 → `bsp_line_sensor` → `line_sensor` → App snapshot/OLED。
- 菜单：PB5/PB10/PB23/PB11 → `bsp_button` → `button` 消抖事件 → `app_menu` → OLED。
- “模块校准与初始化”菜单由 App 编排循迹双表面标定，并读取 `attitude` 的解算状态与欧拉角。
- QD4310：MCAN → `bsp_can` → `qd4310_motor`；非阻塞队列、反馈超时和 bus-off 均可观测。
- 视觉：UART1 → `bsp_maixcam_uart` → `vision_comm`；当前闭环路线见云台执行计划。
- 所有执行命令必须经 App 状态与安全门控，不允许传感器 Module 直接驱动执行器。

## 5. 编译期 Profile

`APP_ACTIVE_PROFILE` 在 `Config/config_params.h` 定义：

| Profile | CAN | 车辆状态 UART | 姿态行为 |
|---|---|---|---|
| `APP_PROFILE_DRIVE`（默认） | 关闭 | 开启 | `ATTITUDE_PROFILE_DRIVE` |
| `APP_PROFILE_DRIVE_DUAL` | 开启 | 关闭 | `ATTITUDE_PROFILE_DRIVE_DUAL` |

Profile 切换会改变参与构建的任务与硬件依赖，切换后必须重新构建并执行相应上板验收。

## 6. 配置真源

- 外设实例、时钟、pin-mux：`empty.syscfg`，只通过 SysConfig MCP 修改。
- 板级固定映射与器件参数：`Config/config_board.h`。
- 周期、阈值、Profile、限幅：`Config/config_params.h`。
- 错误码：`Config/config_errors.h`。
- 最终人工接线核对：`docs/G3519_LQFP64_PIN_AUDIT.md`。

## 7. 已知边界

- 默认 Profile 不启用 CAN/QD4310；文档存在不代表电机闭环默认运行。
- 视觉双轴云台闭环仍是后续路线，不能把参考文档等同于已启用控制功能。
- BMI088 航向长期绝对零漂不可仅靠六轴 IMU 消除；必须承认可观测性边界。
- 软件构建不能替代 CAN 电平/终端、编码器方向和抗干扰、传感器安装方向等实机验证。
