# QD4310 CAN 平衡执行器驱动设计

## 1. 模块定位

QD4310 是小车平衡装置的独立执行器，不替代左右轮 TB6612 行走电机。

- `BSP/bsp_motor.c/.h`：继续控制 TB6612 左右轮，供循迹模块使用。
- `BSP/bsp_qd4310.c/.h`：通过 CAN 控制 QD4310，供后续平衡算法使用。
- `Module/line_follower.c`：未改动，不依赖 QD4310 是否在线。

CAN 或 QD4310 故障只锁止平衡执行器。主程序中的 CAN/QD4310 周期任务会把通信故障保存在驱动状态中，不会因为电机未连接、反馈超时或 CAN bus-off 让循迹调度任务进入连续故障。

## 2. 硬件与总线配置

当前 SysConfig 已配置：

- MSPM0G3507 `CANFD0`；
- `PA12`：MCAN TX，连接外部 CAN 收发器 TXD；
- `PA13`：MCAN RX，连接外部 CAN 收发器 RXD；
- Classic CAN、11-bit 标准帧、1 Mbps；
- QD4310 当前首选节点 ID：`1`（用户已在电机侧配置为 ID 1）；
- QDrive 官方参考例程使用 ID 0；本工程在单电机场景下从首选 ID 1 开始安全扫描 `0x00..0x0F`，并锁定首个合法反馈。

PA12/PA13 不能直接连接 CANH/CANL，必须经过 3.3 V 逻辑兼容的 CAN 收发器。主控、收发器和 QD4310 必须共地；总线两端各使用 120 Ω 终端电阻，支线尽量短。`Config/config_params.h` 中的 `QD4310_NODE_ID` 决定首个探测 ID；自动发现启用后，即使现场 ID 与首选值不一致，也会继续扫描并锁定唯一响应节点。

## 3. 协议实现

控制帧：CAN ID=`0x400 + node_id`，DLC=3，Byte 0 为命令，Byte 1–2 为小端控制量。

| 命令 | 值 | 驱动接口 |
|---|---:|---|
| NOP/请求反馈 | `0x00` | `BSP_QD4310_RequestFeedback()` |
| 使能 | `0x01` | 由 `BSP_QD4310_Arm()` 和状态机管理 |
| 失能 | `0x02` | `Disarm()` / `EmergencyStop()` |
| 电流/力矩 | `0x03` | `SetCurrentRaw()` / `SetCurrentMilliamp()` |
| 速度 | `0x04` | `SetSpeedRpm()` |
| 绝对角度 | `0x05` | `SetAngleMilliRad()` |
| 低速 | `0x06` | `SetLowSpeedRpm()` |
| 角度步进 | `0x07` | `StepAngleMilliRad()` |
| 清除错误 | `0xFB` | `BSP_QD4310_ClearError()` |
| 设置零点 | `0xFE` | `BSP_QD4310_SetZero()` |
| 重启 | `0xFF` | `BSP_QD4310_Reboot()` |

手册说明，`0xFB/0xFE/0xFF` 等超出 `0x00..0x07` 的命令要求电机固件版本高于 Software version 6.2.2。清错、设置零点和重启仅允许在驱动 Disarm 且反馈确认电机已失能后执行。

反馈帧：CAN ID=`0x500 + node_id`，DLC=8。Byte 0 为状态，Byte 1 为错误码，Byte 2–3 为电流 `int16`，Byte 4–5 为转速 `int16`，Byte 6–7 为角度 `uint16`，均为小端。错误位 bit0/1/2/3 分别表示校准、电压、超时、温度异常。

## 4. 安全状态机

1. 上电未识别节点时只发送 NOP 反馈请求，不发送使能；识别唯一节点后立即周期发送 Disarm 并获取反馈，不自动产生运动。
2. 只有 CAN 健康、反馈新鲜且错误码为 0 时，`BSP_QD4310_Arm()` 才成功。
3. Arm 后先确认反馈中的使能标志，再周期发送最新目标。
4. 控制目标超过 `QD4310_CONTROL_WATCHDOG_MS` 未刷新、反馈超时、电机错误或 CAN bus-off/recovering/error-passive，都会立即取消 Arm 并请求失能。
5. 通信恢复后不会自动重新运动，控制算法必须重新检查状态并显式 Arm。
6. 未识别节点时从首选 ID 1 开始按 `0x01, 0x02, ... 0x0F, 0x00` 循环发送 NOP；识别后仅处理该节点，离线后使用较低轮询频率。

## 5. 后续平衡算法接入

手册建议 PID、LQR、MPC 等复杂控制读取反馈并发送电流命令。高频控制优先使用不含物理量换算开销的 `BSP_QD4310_SetCurrentRaw()`。推荐流程：

1. `BSP_QD4310_GetStatus()` 检查 `online`、`error_flags` 和反馈年龄；
2. 调用 `BSP_QD4310_Arm()`；
3. Arm 后立即发送零电流，并按不大于控制看门狗的周期持续刷新电流目标；
4. 姿态或算法异常时调用 `BSP_QD4310_EmergencyStop()`；
5. 故障恢复后重新执行健康检查和 Arm，禁止自动续跑。

## 6. 首次联调

1. 使用 QD4310 上位机完成至少一次电机校准。
2. 将电机设置为唯一 CAN ID；当前现场为 ID 1，`QD4310_NODE_ID=1` 用作优先探测值。
3. 设置保守的 `limit.current` 和最大转速。
4. 将平衡机构架空或解除负载，先确认失能反馈。
5. 验证反馈方向、角度零点和机械正方向。
6. 从零电流开始，以很小电流短时测试，再逐步增加限幅。
7. 带载使用内部速度环/角度环前必须重新整定内部 PID；复杂平衡控制优先采用外部电流控制。
8. 保留独立于软件和 CAN 的电源切断/急停手段。

## 7. 当前限制

`BSP_CAN_Receive()` 是消费式队列接口。目前 QD4310 service 会取走 CAN RX 软件队列中的所有帧，并忽略非本节点反馈。当前 CAN 总线只用于 QD4310 时没有问题；如果后续增加其他 CAN 设备，必须先在 `bsp_can` 层增加按 ID 分发或订阅机制。

## 8. 上电离线诊断

菜单 `QD4310 Motor -> Live Status` 中使用上下键切换到 `CAN/QD Diagnostics`：

- `L:ACK` 且 `TEC` 持续升高：发送帧未被任何节点确认，优先检查收发器供电/使能、CANH/CANL 接线、共地、终端和波特率；
- `TX` 增长、`RX=0` 且 `TEC=0`：总线上可能有节点确认，但应用反馈未返回，检查 QD4310 节点 ID、工作模式和控制帧协议；
- `RX` 增长而 QD `On:0`：检查反馈 ID 是否在 `0x500..0x50F`、DLC 是否为 8；
- `B:1`：控制器已 bus-off，修复物理层后等待驱动恢复，再执行 Safe Restart。
