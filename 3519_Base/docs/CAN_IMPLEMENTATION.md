# CAN 与 QD4310 当前实现

> 目标器件：MSPM0G3519SPMR
> 代码真源：`BSP/bsp_can.*`、`Module/qd4310_motor.*`、`Module/qd4310_protocol.c`
> 物理层：外接 MCP2551；电平与接线门禁见 `MCP2551_ADAPTATION.md`

## 1. MCAN 配置

- MCLK/CPUCLK/HSCLK：80 MHz。
- MCAN：SYSOSC 32 MHz → SYSPLL VCO 160 MHz → SYSPLL1 /4 = 40 MHz。
- Classic CAN、11-bit 标准数据帧、1 Mbps、DLC 0～8；CAN FD/BRS 禁用。
- 位时序：NBRP=0、NTSEG1=33、NTSEG2=4、NSJW=4，采样点 87.5%。
- 引脚：PA12/CANTX、PA13/CANRX；必须经过外部 CAN 收发器，不能直接接 CANH/CANL。
- 消息 RAM：标准过滤器 `[0,4)`、TX Queue `[4,68)`、RX FIFO0 `[68,196)`，区域不重叠。

外设实例、时钟和消息 RAM 的最终机器配置以 `empty.syscfg` 为准。

## 2. BSP 行为

`BSP/bsp_can.h` 提供初始化、自检、非阻塞发送、轮询接收、1 ms 服务、状态查询和 ISR 转发。TX/RX 均为固定容量静态队列，不使用动态内存或阻塞等待。

- 单次 `BSP_CAN_Service()` 最多处理 8 个接收元素和 4 个发送元素。
- ISR 只读取、累计和清除中断状态，队列推进在调度上下文完成。
- bus-off 后停止发送并清除可能过期的待发帧，服务任务以非阻塞方式请求恢复。
- 恢复期间 `BSP_CAN_SendAsync()` 拒绝新发送；“控制器已恢复”不等于“电机已在线”。

## 3. 电机与 CAN ID

| 轴 | Motor ID | 控制 ID | 反馈 ID |
|---|---:|---:|---:|
| Left | 0 | `0x400` | `0x500` |
| Right | 1 | `0x401` | `0x501` |

Motor ID 在 `Config/config_params.h` 中定义，合法范围为 0～15，两轴不得相同。

## 4. 控制帧

控制帧固定为 3 Byte，小端有符号值：

| Byte | 含义 |
|---:|---|
| 0 | 命令字 |
| 1 | 参数 raw 低字节 |
| 2 | 参数 raw 高字节 |

当前命令字：

| 命令 | 值 | 参数 |
|---|---:|---|
| NOP / 请求反馈 | `0x00` | 0 |
| Enable | `0x01` | 0 |
| Disable | `0x02` | 0 |
| Current | `0x03` | `[-10 A, +10 A]` 映射至有符号 16 位；App 当前限幅更严格 |
| Low speed | `0x06` | `[-1000, +1000] rpm` 映射至有符号 16 位；App 当前限幅更严格 |
| Clear error | `0xFB` | 0 |
| Set zero | `0xFE` | 0 |

应用限幅以 `QD4310_CURRENT_LIMIT_A` 和 `QD4310_LOW_SPEED_LIMIT_RPM` 为准；默认分别为 0.20 A 与 5 rpm，用于低能量联调。

## 5. 反馈帧

反馈帧固定为 8 Byte：

| Byte | 含义 |
|---:|---|
| 0 | status；bit0 表示 enabled，高 4 bit 为 mode |
| 1 | error code；非零会锁存电机故障事件 |
| 2～3 | current raw，小端 `int16_t`，满量程 ±10 A |
| 4～5 | speed raw，小端 `int16_t`，满量程 ±1000 rpm |
| 6～7 | angle raw，小端 `uint16_t`，0～65535 映射 0～2π |

每轴维护 sequence、online、stale、fault_latched、disable_confirmed 和最后反馈时间。默认 20 ms 未收到反馈即判定 stale；收到 Disable 后必须等到后续反馈确认 enabled 清零，不能仅以“命令已入队”视为安全失能。

## 6. Profile 与安全门禁

- 默认 `APP_PROFILE_DRIVE` 不启用 CAN 任务。
- `APP_PROFILE_DRIVE_DUAL` 启用 CAN/QD4310，并切换姿态 Profile。
- 上电、故障、通信丢失、bus-off、超时和调度安全请求均不得自动使能电机。
- 首次动作必须架空/脱载、限流限速，并具备独立断电或急停手段。

## 7. 实板检查

1. 按 `MCP2551_ADAPTATION.md` 确认 5 V、RS、RXD 电平转换和共地。
2. 总线两端各 120 Ω，断电测量 CANH-CANL 约 60 Ω。
3. 用分析仪确认 1 Mbps Classic CAN、标准帧、ACK 和 ID 0/1 映射。
4. 先确认周期 Disable 与 8-byte 反馈，再测试 SetZero、清故障和低能量指令。
5. 注入单电机掉电、总线断线、错误波特率和 bus-off，确认双轴保持失能且状态可观测。
