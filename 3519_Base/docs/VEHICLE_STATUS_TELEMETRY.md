# 车辆状态串口遥测协议

## 1. 目标

UART0 周期遥测只发送 App 层车辆状态，不再发送原始 IMU、温度、bias 或温补诊断字段。当前 V1 状态包含：

- 姿态解算结果：roll、pitch、yaw。
- 循迹处理结果：位置、数字掩码、有效通道数、归一化误差、滤波误差、置信度、状态、序号和漏帧计数。

文本日志默认关闭，避免 ASCII 与 VOFA+ JustFloat 二进制帧混流。

## 2. App 数据契约

`App/app_vehicle_status.h` 定义 `App_VehicleStatus_t`：

- `version`：结构和线路布局版本。
- `size_bytes`：当前 DTO 大小。
- `sequence`、`timestamp_ms`：车辆快照元数据。
- `valid_mask`：各状态分区是否有效。
- `attitude`：App 自有姿态 DTO。
- `line`：App 自有循迹 DTO。

新增车辆状态时应把字段追加在结构末尾、增加新的 `valid_mask` 位，并提升 `APP_VEHICLE_STATUS_VERSION`；禁止复用或重排现有字段。

## 3. V1 JustFloat 通道

发送周期由 `APP_VEHICLE_STATUS_TELEMETRY_PERIOD_MS` 配置，默认 50 ms（20 Hz）。每帧包含 14 个小端 `float32`，帧尾为 `00 00 80 7F`，总长 60 bytes；相较旧 26 通道、108 bytes 的 IMU 诊断帧减少约 44%。

| 通道 | 字段 | 单位/说明 |
|---:|---|---|
| 0 | version | 当前为 1 |
| 1 | valid_mask | bit0=姿态，bit1=循迹 |
| 2 | roll | deg |
| 3 | pitch | deg |
| 4 | yaw | deg |
| 5 | line position | 0.1 mm |
| 6 | line digital mask | 8 路位图 |
| 7 | line active count | 路数 |
| 8 | line normalized error | 无量纲 |
| 9 | line filtered error | 无量纲 |
| 10 | line confidence | 0.0..1.0 |
| 11 | line status | `LineSensor_Status_t` 数值 |
| 12 | line sequence | 以 float 表示的诊断序号 |
| 13 | line dropped frames | 以 float 表示的累计漏帧数 |

某分区无效时，对应 `valid_mask` 位为 0，并且该分区通道填 0。姿态上电校准期间仍可发送循迹分区，避免一个未就绪模块阻断其他状态上报。

## 4. 扩展规则

1. 现有通道索引保持不变，新字段只能追加到末尾。
2. 增加通道时同步提升版本并更新上位机解析配置。
3. 单帧不得超过 `Debug_SendFloat()` 当前 31 通道上限。
4. 遥测队列满时允许丢帧，不得等待 UART 发送完成或阻塞控制任务。