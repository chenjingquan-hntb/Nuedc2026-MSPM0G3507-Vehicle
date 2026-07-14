# OLED + IMU + 循迹模块协同测试执行计划

## 1. 测试目标

在保留现有 CAN、OLED、BMI088 和循迹适配成果的前提下，临时停止 CAN 的应用侧运行，使用 OLED 同屏观察 BMI088 三轴陀螺仪与八路循迹数据，验证 SPI、ADC/定时器事件链、I2C 异步刷新和 1 ms 协作式调度能否稳定并行。

本计划的首要目标是验证数据链路与调度稳定性，不在首轮引入电机控制、CAN 报文、循迹闭环或新的 BSP 接口。

## 2. 当前基线

| 模块 | 当前实现 | 运行节奏 | 本轮关注点 |
|---|---|---:|---|
| BMI088 | SPI1，PB7/PB8/PB9，PB6/PB27 片选 | 2 ms 读取 accel/gyro | 显示 gyro X/Y/Z，确认轴向、符号和连续性 |
| 姿态解算 | `Attitude_Update()` 随 IMU 任务运行 | 2 ms | 保持运行，用于覆盖实际 CPU 负载，不在 OLED 显示 |
| 循迹 | TIMG0 250 us 触发 ADC0，8 通道双缓冲 | 2 ms/完整帧，1 ms 服务 | 显示 L1-L8 raw；标定后再验收位置/掩码 |
| OLED | SSD1315，I2C 400 kHz，8 page 异步刷新 | 1 ms 服务，100 ms 请求刷新 | 完整刷新不得阻塞 1 ms 调度 |
| CAN | Classic CAN 1 Mbps，PA12/PA13 | 1 ms 服务 | 本轮停止 BSP 初始化、自检和任务注册 |
| 调度器 | 1 ms tick，按注册顺序合作运行 | 8 个现有任务 | `offset_ms`/`budget_us` 尚未生效，overrun 返回存在粘滞问题 |

当前链接结果约使用 Flash `0x9268/0x20000`（28.6%）、SRAM `0x0C33/0x8000`（9.5%），联合显示 DTO 和格式化逻辑具有充足余量。

## 3. 数据与控制链路

```text
SPI1 -> BSP_SPI -> Imu_ReadGyro -----------+
                                            |
TIMG0 -> ADC0 ISR -> BSP_LineSensor         +-> App display snapshot
                    -> LineSensor_Service --+          |
                                                       v
                                              Oled_ShowSensorData
                                                       |
I2C1 ISR <- BSP_I2C <- Oled_Service <------------------+
```

- App 负责读取两个 Module 的最新快照并组合显示 DTO。
- OLED Module 不 include 或调用 `line_sensor.h`，避免同层模块直接依赖。
- 500 Hz 采样结果不逐帧推送到 OLED；OLED 只以 10 Hz 显示最新快照。
- 快照允许最多约一个 IMU/循迹周期的时间偏差；显示用途不要求硬同步。

## 4. CAN 临时暂停策略

### 4.1 推荐方案：应用静默

新增 App 级编译期开关，例如 `APP_CAN_ENABLED=0U`，并在 `main.c` 中条件编译以下路径：

1. `BSP_CAN_Init()` 与 `BSP_CAN_SelfTest()`。
2. `can_service_task()`。
3. `CAN_Service` 调度任务注册。
4. CAN 启动日志。

保留 `empty.syscfg`、`bsp_can.c/.h` 和 `isr.c`，不删除 MCAN 实例，不改消息 RAM、引脚或时钟。恢复时只需把开关改回 1 并重新构建。

注意：`SYSCFG_DL_init()` 仍会给 MCAN 上电并配置为 Normal，应用静默只保证 CAN NVIC 不开启、CPU 不执行 CAN 服务且不会由软件发帧。实板联合测试时应断开 TJA1051T/CAN 总线连接，获得物理隔离。

### 4.2 不在首轮采用的方案

| 方案 | 适用场景 | 代价 |
|---|---|---|
| BSP 硬静默 | 必须保持 SysConfig 实例，但要求 MCAN 进入 SW_INIT/收发器 Silent | 需要新增或调整 BSP 公共接口，实施前需用户批准 |
| SysConfig 移除 MCAN | 需要释放 PA12/PA13、CANCLK 或功耗 | 需通过 SysConfig MCP 修改，并同步解决 `bsp_can.c` 的生成宏/构建依赖 |

## 5. OLED 显示设计

### 5.1 显示 DTO

在 `oled.h` 定义显示专用数据结构，至少包含：

- `gyro_x_dps`、`gyro_y_dps`、`gyro_z_dps`。
- `line_raw[8]`、`line_sequence`。
- `line_position_0p1_mm`、`line_mask`。
- OLED 自身的循迹显示状态枚举，由 App 从 `LineSensor_Status_t` 映射。

建议新增 `Oled_ShowSensorData()`，保留现有异步 `Oled_Service()`。OLED Module 只接收已复制的数据，不保存来自其他 Module 的指针。

### 5.2 页面布局

| Page | 未标定/已标定共同内容 |
|---:|---|
| 0 | `GX:+0000.0 DPS` |
| 1 | `GY:+0000.0 DPS` |
| 2 | `GZ:+0000.0 DPS` |
| 3 | `L1:0000 L2:0000` |
| 4 | `L3:0000 L4:0000` |
| 5 | `L5:0000 L6:0000` |
| 6 | `L7:0000 L8:0000` |
| 7 | 未标定：`Q:0000 M:-- S:C`；已标定：`P:+000.0 M:FF S:V` |

状态字符建议：`C` 未标定、`V` 有效、`L` 丢线、`W` 宽线、`S` 陈旧、`F` 硬件故障。

## 6. 实施阶段

### Phase A：冻结基线

1. 记录当前分支、`git status`、未跟踪 CAN/OLED 文件和共享文件差异。
2. 创建 `feat/app-sensor-integration` 分支或等价可回退检查点。
3. 使用 CCS Project MCP `buildProject` 验证当前 Debug 基线零错误。
4. 不提交 `.claude/`、规划文件或无关用户改动。

验收：当前 `Debug/Enpty.out` 可生成，工作树边界清楚，任何后续修改都能逐文件回退。

### Phase B：建立安静的测试运行模式

1. 加入 `APP_CAN_ENABLED=0U`，跳过 CAN 初始化、自检和任务注册。
2. 首轮不注册 `IMU_Debug` 的 50 ms 阻塞 UART 输出，只保留启动/故障日志。
3. 保留 `LineReport` 的一次自检结果；完成后不得周期输出大量数据。
4. 修正或隔离调度器 overrun 粘滞返回，避免一次丢 tick 触发持续告警反馈。

验收：任务表中无 `CAN_Service` 和周期 `IMU_Debug`；启动日志只出现一次；无持续 UART 输出。

### Phase C：联合显示实现

1. 扩展 OLED DTO、状态映射和整数/定点格式化。
2. App 显示任务先读取 `LineSensor_GetData()`，再复制最新 gyro 缓存。
3. `ERR_BUSY` 只表示尚无首帧或 OLED 正忙，按可恢复状态处理。
4. `ERR_TIMEOUT`、`ERR_FAULT`、`ERR_NACK` 必须向上传播并在 OLED/日志中留下可观测状态。
5. 保持 100 ms 刷新请求与 1 ms OLED 服务，不把 500 Hz 数据直接驱动 I2C。

验收：OLED 不依赖 IMU/循迹头文件；App 是唯一数据组合者；所有返回值已检查。

### Phase D：静态与单元测试

1. 为联合 DTO 增加 NULL、raw=0/4095、gyro 正负边界、NaN/越界和各状态字符测试。
2. 把现有 `test_oled.c` 接入可执行 runner；确认 `INCLUDE_TESTS` 下测试确实运行。
3. 保留循迹已有标定、极性、滞回、通道顺序、序号和 dropped frame 测试。
4. 扫描 Module/App 无 `DL_xxx`，OLED 无 peer Module include，新增函数/文件不超规范限制。

验收：所有测试返回 `ERR_OK`，TI Arm Clang 零警告，`git diff --check` 通过。

### Phase E：CCS 构建与烧录

1. 仅用 `buildProject` 构建 `Enpty` Debug。
2. 若已有调试会话，按“build -> loadProgram(Debug/Enpty.out) -> continue”加载，禁止用 restart 代替重新加载。
3. 记录 Flash/SRAM 使用量，建议仍低于 40%/20%。

验收：`success=true`、`errors=[]`，生成当前时间戳的 `Debug/Enpty.out`。

### Phase F：分级实板测试

1. 电气预检：断开 CAN；OLED 使用 3.3 V；循迹板使用稳定 5 V、共地；测量 OUT 黑/白/上电瞬态不超过 MCU ADC 允许范围。
2. 单模块冒烟：先确认 OLED 初始化，再分别动作三个 gyro 轴、逐路遮挡/过线 L1-L8。
3. 未标定联合测试：状态应为 `C`，raw 和 sequence 持续变化，不验收 position/mask。
4. 标定测试：采集白底和黑线各 64 帧，审核后写入 `config_params.h` 或通过运行时接口加载。
5. 已标定联合测试：CH1/左侧应为负位置，CH8/右侧应为正位置，mask 与实际覆盖通道一致。
6. 组合动作：同时旋转板卡并横移黑线，OLED 继续以约 10 Hz 更新且无冻结、撕裂或复位。
7. 稳定性：连续运行至少 10 分钟，观察 sequence、dropped_frames、状态和调度统计。

## 7. 验收矩阵

| 项目 | 通过标准 |
|---|---|
| CAN 暂停 | 无 CAN 初始化日志、无 `CAN_Service` 任务、无软件发帧；测试时物理断开 CAN |
| OLED 启动 | 上电后 500 ms 内进入可刷新状态，无 NACK/timeout/fault |
| OLED 刷新 | 目标约 10 Hz，连续动作时无明显停顿，完整帧刷新不造成持续 tick 丢失 |
| Gyro | X/Y/Z 对应轴旋转时符号和幅值变化合理，静止时数据连续无 ERR |
| 循迹 raw | 8 路均在 0..4095，逐路刺激只影响预期通道，sequence 约增加 500/s |
| 未标定状态 | `S:C`，不把 position/mask 作为有效结果 |
| 已标定位置 | 左移为负、右移为正、中心接近 0，丢线/宽线状态可复现 |
| 数据完整性 | `dropped_frames` 在稳定运行阶段不增长，状态无 STALE/HARDWARE_FAULT |
| 调度稳定性 | 启动阶段后 60 s 内 `tick_missed` 不增长；无持续 overrun 日志反馈 |
| 资源 | 构建零警告，Flash <40%，SRAM <20% |

## 8. 风险与回退

| 风险 | 处置 | 回退点 |
|---|---|---|
| 当前 CAN/OLED 仍是未提交工作树改动 | 实施前建立独立分支/检查点，禁止整体还原共享文件 | 回退联合显示相关提交，不删除已有适配文件 |
| UART 阻塞导致伪 overrun | 测试模式禁用周期六轴打印 | 恢复 UART 开关，不改 Debug BSP |
| 循迹未标定导致位置无意义 | 首轮只验 raw，标定后再验 position/mask | 保持 `COMPILED_CALIBRATION_VALID=0` |
| OLED 全屏刷新接近调度预算 | 保持 10 Hz、按 page 异步发送；必要时降低到 5 Hz | 只改 `OLED_REFRESH_PERIOD_MS` |
| CAN 仍由 SysConfig 处于 Normal | 测试时物理断开；需要硬静默时另行批准 BSP/SysConfig 方案 | `APP_CAN_ENABLED=1U` 恢复原应用路径 |
| 调度 offset/budget 名存实亡 | 不用它们证明时序；以 tick delta 和实板稳定性验收 | 调度器修复独立提交，可单独回退 |

## 9. 预计文件边界

首轮推荐只修改：

- `Config/config_params.h`：测试模式开关。
- `main.c`：CAN/串口任务门控与联合快照组合。
- `Module/oled.h/.c`：联合显示 DTO、渲染和状态映射接口。
- `Test/test_oled.c`（必要时新增头文件/runner）：显示边界测试。
- `App/app_scheduler.c`：仅在实施 overrun 粘滞修复时改动，并独立提交。

首轮不修改：`empty.syscfg`、CCS 工程元数据、`bsp_can.*`、`bsp_i2c.*`、`bsp_line_sensor.*`、`imu.*`、`line_sensor.*` 和 `isr.c`。
