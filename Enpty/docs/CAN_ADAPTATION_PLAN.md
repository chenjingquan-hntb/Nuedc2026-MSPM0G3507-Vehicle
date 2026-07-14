# TJA1051T CAN 模块适配开发计划

## 1. 目标与本轮边界

本计划面向 MSPM0G3507 的 MCAN 控制器、TJA1051 系列高速 CAN 收发器和 QD4310 无刷电机驱控一体板，目标是在现有 `Enpty` 工程中建立非阻塞、可测试、可扩展的电机 CAN 控制链路。

本轮只完成工程审计和编码计划，不修改固件、工程元数据或 `empty.syscfg`。正式编码前仍需确认第 10 节的硬件和协议资料，并取得新增 `BSP/bsp_can.h/.c` 公共接口的明确许可。

## 2. 已确认的工程现状

- 目标器件：MSPM0G3507，开发板：LP-MSPM0G3507，SDK：MSPM0 SDK 2.10.00.04。
- 工程使用 1 ms tick 的非抢占协作式调度，任务必须快速返回，不能用阻塞等待完成 CAN 收发。
- 当前 SysConfig 未配置 MCAN；已占用 PB2/PB3、PB6/PB7/PB8/PB9、PB22、PB27、TIMG12、UART0 等资源。
- PA12/PA13 当前未被占用，SDK 同板卡 MCAN 示例使用：
  - PA12：CANFD0 CANTX，BoosterPack 32 脚或 J26-1。
  - PA13：CANFD0 CANRX，BoosterPack 31 脚或 J26-3。
- `isr.c` 已用于集中放置 ISR 入口，可沿用“ISR 入口转发到 BSP”的模式。
- 项目规范要求同层模块使用事件通信，但当前工程没有 `System/sys_event.c/.h` 实现。
- 工作树已有未提交的 OLED、SysConfig 和 CCS 工程配置改动，CAN 开发必须在其基础上增量实施，不覆盖或回滚。

## 2.1 QD4310 已冻结链路要求

- 协议类型：Classic CAN，不使用 CAN FD 或 BRS。
- 帧类型：仅使用数据帧，不使用远程帧。
- 标识符：11 位标准帧，不使用 29 位扩展帧。
- 数据长度：0 至 8 Byte。
- 总线波特率：1 Mbps。

CAN ID、命令字、控制模式、数据端序、缩放系数和反馈帧尚未提供，因此当前只冻结链路层和驱动架构，不推测任何可能导致电机误动作的控制数据。

## 3. 芯片职责与硬件约束

### 3.1 职责边界

TJA1051T 是物理层收发器，只负责 MCU 的 `TXD/RXD` 与总线的 `CANH/CANL` 之间的电气转换。帧格式、仲裁、过滤、消息 RAM、错误计数和 bus-off 由 MSPM0G3507 的 MCAN 控制器负责。

因此软件的主要驱动对象是 MCAN，不应为 TJA1051T 设计 SPI/I2C 寄存器驱动。收发器软件只可能涉及模式控制 GPIO，例如 `S`、`EN` 或模块板上的使能脚。

### 3.2 料号后缀门禁

NXP 官方资料明确区分以下变体：

- `TJA1051T/3`：带 `VIO`，允许直接连接 3 V 至 5 V MCU。
- `TJA1051T/E`：带 `EN`，可进入低电流 Off 模式。
- 普通 `TJA1051T`：具有 Silent mode，但不能把 `/3` 的 3.3 V 直连结论直接套用。

MSPM0G3507 是 3.3 V MCU。在完整料号、模块原理图和电平转换电路未确认前，禁止假定普通 5 V TJA1051T 的 `TXD/RXD` 可安全直连 MSPM0。

### 3.3 建议接线（待料号确认）

| MSPM0/LaunchPad | TJA1051 模块 | 说明 |
|---|---|---|
| PA12 / BP32 / J26-1 | TXD | MCU CANTX 输出到收发器 |
| PA13 / BP31 / J26-3 | RXD | 收发器输出到 MCU CANRX |
| +5 V | VCC | 仅按模块原理图和额定电压供电 |
| 3.3 V | VIO | 仅适用于带独立 VIO 的 `/3` 变体/模块 |
| GPIO 或固定电平 | S / EN | 按具体变体定义 Normal、Silent 或 Off |
| GND | GND | 非隔离模块必须共地 |
| CANH / CANL | CAN 总线 | 使用双绞线，保持支线尽量短 |

总线两端各使用一个 120 Ω 终端，断电后 CANH 与 CANL 之间通常应测得约 60 Ω。若模块自带可切换 120 Ω 电阻，必须根据节点是否位于物理端点决定是否启用，不能每个节点都接终端。

## 4. 建议的软件架构

```text
App / Strategy
      |
      v
Module/comm_can       帧语义、节点协议、超时、周期消息
      |
      v
BSP/bsp_can           MCAN 消息 RAM、过滤器、中断、固定队列、bus-off
      |
      v
SysConfig + DriverLib CANFD0
      |
      v
TJA1051T              TXD/RXD <-> CANH/CANL
```

建议将开发拆成两个独立范围：

1. `BSP_CAN`：提供与上层协议无关的原始 CAN 帧收发。
2. `CommCan`：在用户给出报文 ID、数据布局、周期、超时和节点角色后实现业务协议。

如果目前只需要验证硬件通信，可以先交付 `BSP_CAN` 和测试桩，不提前虚构 `CommCan` 协议。

## 5. BSP CAN 接口规划

### 5.1 数据类型

建议首版 `BspCan_Frame_t` 只包含 QD4310 所需字段：

- `id`：11 位标识符，有效范围 `0x000` 至 `0x7FF`。
- `length`：有效载荷字节数。
- `data[8]`：固定容量，只有前 `length` 字节有效。

禁止使用编译器相关位域映射 MCAN 寄存器，禁止向上层暴露 `DL_MCAN_*` 类型。

### 5.2 公共接口候选

| 接口 | 行为 |
|---|---|
| `BSP_CAN_Init()` | 初始化软件队列、状态和 MCAN 中断 |
| `BSP_CAN_DeInit()` | 禁止收发和中断，清队列并进入安全模式 |
| `BSP_CAN_SelfTest()` | 在上总线前验证控制器、消息 RAM和内部回环 |
| `BSP_CAN_SendAsync()` | 校验并放入固定 TX 队列，立即返回 |
| `BSP_CAN_Receive()` | 从固定 RX 队列取一帧，无数据返回 `ERR_NOT_FOUND` |
| `BSP_CAN_Service()` | 调度上下文中推进 TX、错误恢复和统计处理 |
| `BSP_CAN_GetStatus()` | 返回错误主动/被动、bus-off、队列深度和溢出计数 |
| `BSP_CAN_IRQHandler()` | 仅由 `isr.c` 的 MCAN ISR 入口调用 |

接口名称和签名在编码前再做一次规范审查，确保每个函数参数不超过 5 个、返回值均被处理、每个函数不超过 60 行。

### 5.3 队列与并发

- 使用静态分配、固定容量的 TX/RX 环形队列，不使用动态内存。
- 首版建议 Classic CAN 队列元素只保存 8 字节数据，降低 RAM 和 ISR 复制开销。
- ISR 与主循环共享的索引使用窄临界区或单生产者/单消费者模型；不在 ISR 中打印日志、浮点计算或阻塞。
- RX ISR 每次处理有界数量的 FIFO 元素，读取消息 RAM、确认 FIFO、写软件队列并置位事件。
- TX 完成 ISR 只记录完成/错误状态；下一帧装载由 `BSP_CAN_Service()` 在调度上下文完成。
- 队列满不得静默覆盖：返回 `ERR_BUSY`，并累计 `tx_rejected` 或 `rx_overflow`。

### 5.4 过滤和帧策略

- 正式版本使用硬件白名单，只接收 QD4310 反馈和故障 ID。
- 在报文矩阵尚未取得的首次抓包阶段，可临时设置一个 `0x000` 至 `0x7FF` 标准 ID 范围过滤器，将标准数据帧送入 RX FIFO0；抓包结束后必须替换为白名单。
- 全局拒绝 29 位扩展帧、远程帧和未匹配帧。
- 固定使用 Classic CAN、DLC 0 至 8；不为 CAN FD/BRS/64 Byte 预留运行时分支。
- 软件再次校验 `id <= 0x7FF`、`length <= 8`，防止异常消息 RAM 内容进入上层。

## 6. 事件与调度接入

项目规范要求 Module 同层通信通过事件机制，但当前事件系统仅存在于规范文档。建议先完成一个最小固定队列事件实现：

- `EVENT_CAN_RX_READY`：RX 队列从空变为非空时发布一次。
- `EVENT_CAN_TX_COMPLETE`：需要上层确认发送结果时发布。
- `EVENT_CAN_BUS_OFF`：进入 bus-off 时发布。
- `EVENT_CAN_RECOVERED`：控制器恢复正常时发布。

事件本身不携带指向 ISR 临时变量的指针。上层收到 `EVENT_CAN_RX_READY` 后，在调度上下文循环调用 `BSP_CAN_Receive()`，并设置每轮最大处理帧数，避免饿死 IMU/OLED 任务。

如果用户不希望本阶段新增 `sys_event`，首阶段可以暂时由 `CommCan_Service()` 周期轮询 BSP 队列，但这只能作为明确记录的过渡方案，不能用于 Module 间直接调用。

建议新增 1 ms 或 2 ms 的 `CAN_Service` 调度任务，预算在实测后确定；报文解析和业务处理应拆成独立、有限工作量的任务。

## 7. SysConfig 配置计划

所有以下修改只能通过 SysConfig MCP 完成：

1. 打开当前 `empty.syscfg`，重新读取当前实例和错误状态。
2. 新增 MCAN 实例，建议实例名 `CAN0`，分配 `CANFD0`。
3. 分配 PA12 为 CANTX、PA13 为 CANRX，并验证与当前 OLED/BMI088/UART/LED 无冲突。
4. 保留当前 80 MHz HSCLK，单独启用 `SYSPLL1 = 40 MHz` 并选择为 MCAN 时钟源，避免增加 HFXT 依赖或改变 CPU 时钟。
5. 在 SysConfig 中设置 nominal bit rate 为 1 Mbps、采样点约 87.5%。TI 同器件 1 Mbps 示例的交叉验证值为：实际 Prescaler=1、40 TQ/bit；DriverLib 编码 `NBRP=0`、`NTSEG1=33`、`NTSEG2=4`、`NSJW=4`。
6. 关闭 FD mode、BRS 和 transmitter delay compensation；data bit timing 不参与运行。
7. 消息 RAM 首版规划：标准 ID filter 至少 1 个、RX FIFO0 建议 8 帧、TX FIFO/Queue 建议 4 帧、TX Event FIFO 建议 4 项；扩展 ID filter、RX FIFO1 和 dedicated RX buffer 设为 0。
8. 报文表未到位前使用临时标准 ID 全范围过滤器；报文表到位后替换为精确白名单并重新核算 filter 数量。
9. 开启 RX FIFO new message、TX complete、error warning、error passive、bus-off、消息 RAM访问故障等必要中断，并统一路由到可控中断线。
10. 禁止 silent/monitor/loopback 作为量产默认模式；内部 loopback 仅供自检。
11. 保存后使用时钟追踪确认 MCAN 输入为 40 MHz，并核对生成位时序确实为 1 Mbps；禁止直接编辑生成文件。
12. 检查 SysConfig errors/warnings 和 PA12/PA13 资源冲突后再进入编码。

SDK 的 BSL CAN 示例已在同一 MSPM0G3507 上验证 40 MHz MCAN 时钟和 1 Mbps nominal bit rate；本项目复用其位时序方法，但由现有 SYSPLL1 提供 40 MHz 时钟。

## 7.1 电机控制安全前置状态

CAN 底层可收发不等于允许电机动作。`CommCan`/QD4310 协议层必须具备以下状态门禁：

- 上电默认禁止输出控制命令，直到 CAN 初始化、自检、总线状态和 QD4310 在线状态均正常。
- 未取得完整报文定义前，只允许内部回环、总线监听和无动作诊断，不发送猜测的控制帧。
- 控制命令使用最新值语义；队列中旧的转矩、速度或位置指令不能在总线恢复后补发。
- 通信超时立即发布 `EVENT_CAN_COMM_LOST`，App 进入预先定义的安全停机流程。
- 急停/禁用命令不得被普通遥测或调试报文阻塞；具体 CAN ID 和数据编码必须来自 QD4310 官方报文表。
- bus-off 恢复后不得自动恢复之前的运动目标，必须重新完成在线确认并由 App 显式解锁。

## 8. 错误处理与恢复策略

- 参数非法：`ERR_PARAM`；ID、DLC 或模式超范围：`ERR_RANGE`。
- 未初始化：`ERR_NOT_INIT`；队列或硬件暂不可用：`ERR_BUSY`。
- bus-off 或控制器故障：`ERR_COMM_LOST`/`ERR_FAULT`，同时更新状态和事件。
- 进入 error passive 或 bus-off 时停止接受新的普通发送请求，避免队列持续增长。
- bus-off 后默认丢弃已过时的控制帧，不能在恢复后突发发送旧命令；是否保留诊断帧由上层协议定义。
- 恢复过程必须是非阻塞状态机，禁止延时循环；恢复次数和最近错误码需可查询。
- ISR 只记录原始错误标志，日志在主循环限频输出，避免错误风暴拖垮调度器。

## 9. 编码与验证阶段

### Phase A：需求冻结与电气确认

- 确认完整料号/模块原理图、VCC/VIO、电平转换和模式脚。
- 确认总线拓扑、终端、电缆、协议、位率、ID 表和测试对端。
- 用户批准新增 BSP CAN 公共接口。

### Phase B：SysConfig 与最小控制器验证

- 通过 SysConfig MCP 添加 MCAN、引脚、时钟、消息 RAM、过滤器和中断。
- 先做内部 loopback，验证控制器、消息 RAM、TX/RX 数据一致性和错误路径。
- 使用 CCS Project MCP `buildProject` 完成全量构建；不直接运行 make/gmake。

### Phase C：BSP CAN 实现

- 实现静态 TX/RX 队列、非阻塞 API、ISR 转发、状态统计和 bus-off 状态机。
- 在 `isr.c` 增加 MCAN ISR 入口，所有 DriverLib 调用限制在 BSP/ISR边界内。
- 增加参数、边界、未初始化、队列满、过滤器、错误状态测试。

### Phase D：物理总线联调

- 使用第二节点或 CAN 分析仪提供 ACK；单节点正常模式发送无法证明链路正常。
- 验证 11 位数据帧收发、过滤、持续流量、队列溢出、断线和位率不匹配。
- 用示波器/分析仪核对 TXD、RXD、CANH、CANL、实际位率和错误帧。
- 测试 Silent/Off 控制脚（若模块具备）以及断电时对总线的被动行为。

### Phase E：Module 协议与 App 接入

- 根据报文矩阵实现 `Module/comm_can.c/.h`，完成编解码、节点超时、心跳和业务事件。
- 注册有限预算的服务任务，不在 ISR 或事件回调中完成复杂解析。
- 增加协议黄金向量、超时、重复帧、乱序和非法载荷测试。

### Phase F：回归与交付

- 运行 CAN 专项测试、现有 OLED/BMI088 回归和 CCS 全量构建。
- 实板运行至少覆盖空闲、典型负载和高负载场景，记录丢帧、错误、bus-off 和调度 overrun 统计。
- 更新接线、ID 表、位率、过滤器、队列容量、已知边界和恢复策略文档。

## 10. 实施前需要用户提供的信息

1. TJA1051 模块正反面清晰照片、购买链接或原理图，以及芯片完整丝印（特别是 `/3`、`/E` 等后缀）。
2. 模块引脚表：VCC、VIO、TXD、RXD、S/EN、CANH、CANL，以及板载终端和电平转换情况。
3. QD4310 完整报文矩阵：每个标准 ID 的方向、周期、超时、DLC、字节布局、端序、缩放、校验和失效值。
4. 控制状态机：使能/禁用、模式切换、速度/转矩/位置指令、急停、故障清除和上电握手顺序。
5. 总线拓扑：节点数量、最长线缆、支线长度、两端终端位置、是否隔离、各节点供电方式。
6. 计划使用 J26 还是 BoosterPack 排针连接模块，以及可否使用 PA12/PA13。
7. 可用测试设备：第二块 CAN 节点、支持 1 Mbps Classic CAN 的 USB-CAN 分析仪、示波器或逻辑分析仪。

## 11. QD4310 首版链路基线

首版固定采用：Classic CAN、1 Mbps、11 位标准数据帧、DLC 0 至 8、自动重发、非阻塞固定队列和 bus-off 非阻塞恢复。

CAN FD、BRS、29 位扩展帧、远程帧和 64 字节数据明确不在 QD4310 适配范围内。报文 ID 未取得前，临时全标准 ID 过滤仅用于监听和抓包，不作为量产配置。

## 12. 验收标准

- SysConfig 无 error/warning，PA12/PA13 和 MCAN 时钟无资源冲突，实际 bit rate 可追踪。
- MCAN 输入时钟为 40 MHz，分析仪测得 nominal bit rate 为 1 Mbps，采样点与 SysConfig 结果一致。
- CCS `buildProject` 全量构建成功，无新增编译警告。
- 内部 loopback 连续测试无数据错误；外部总线双向收发、ACK 和过滤验证通过。
- 队列满、非法 ID/DLC、error passive、bus-off 和恢复均有确定返回值、事件和统计。
- 扩展帧、远程帧、FD 帧和非白名单 ID 均被拒绝；临时抓包过滤器不进入正式交付配置。
- 通信丢失和 bus-off 恢复后电机不会自动恢复运动，安全停机和重新解锁路径验证通过。
- CAN 高负载下 IMU/OLED 调度无不可接受的 overrun，ISR 满足 5 us 目标或给出测量与优化记录。
- 所有新函数、文件、命名、生命周期、入口检查、返回值和测试满足 `CODING_STANDARD.md`。
- 文档明确记录未验证的硬件边界，不把内部 loopback 误报为 TJA1051T 物理链路通过。
