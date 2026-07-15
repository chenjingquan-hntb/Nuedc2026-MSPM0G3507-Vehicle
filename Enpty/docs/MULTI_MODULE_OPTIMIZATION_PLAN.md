# 多模块协作与严格时序优化计划

## 1. 目标

本计划基于 2026-07-15 全仓时序审计，目标是在保持 NoRTOS 和现有分层的前提下，建立可测量、可降级、不会因单个外设故障拖死全机的运行基座，并为后续赛题状态机和新增模块保留稳定接口。

完成后必须满足：

- 运行期不调用 blocking UART/SPI API，不使用 busy-wait 延时。
- 每个周期任务有真实 phase、deadline、WCET 和失败策略。
- 任一非关键模块故障不得阻止 IMU、循迹、控制和安全任务继续执行。
- ISR 只做寄存器读写、短状态更新和事件发布，实测均不超过 5 us。
- 通讯队列饱和时只能丢包、降级或返回 `ERR_BUSY`，不得等待资源。
- App 状态机不直接访问 DriverLib/BSP，不在状态回调中执行长计算或硬件传输。
- 硬件 watchdog 只由健康监控任务在系统健康时喂狗，不能在 ISR 或主循环无条件喂狗。

## 2. 实施边界

### 2.1 保持 NoRTOS

第一阶段继续采用合作式调度，不立即引入 RTOS。当前系统适合先修复确定性问题，避免同时承担任务栈、同步原语和优先级反转等新风险。

保持 NoRTOS 的验收边界：

- 1 ms 窗口内，任务 WCET 与中断干扰总和不超过 800 us。
- 单个合作式任务 WCET 不超过 300 us；更长工作必须拆成状态机步骤。
- 所有周期任务的实测平均 CPU 利用率不超过 60%。
- 不依赖会在调用线程阻塞的第三方协议栈。

只有在电机闭环需要多个可抢占控制线程、引入阻塞式协议栈，或上述边界无法保持时，才评估 RTOS。高速电流环、PWM 安全关断等硬实时逻辑即使引入 RTOS，也应继续留在定时器/保护 ISR。

### 2.2 已授权变更

- 允许通过 SysConfig MCP 修改 `empty.syscfg`。
- 允许为 UART DMA、微秒计时和 watchdog 新增或扩展 BSP/System 接口。
- 允许调整 UART0 引脚、FIFO、DMA trigger、DMA channel 和中断配置。
- `.syscfg` 只能通过 SysConfig MCP 修改；工程元数据只能通过 CCS Project MCP 管理。

## 3. 目标架构

```text
Hardware IRQ
    -> isr.c
        -> BSP short handler / Event_PublishFromISR

BSP async engines
    UART DMA | SPI DMA | I2C FIFO IRQ | CAN queues | ADC double buffer
        -> Module service/state machine
            -> immutable snapshot + event
                -> App FSM
                    -> replaceable App Strategy
                        -> command gateway -> Module -> BSP

System services
    SysTime | Event Queue | Scheduler | Debug Queue | Health | Watchdog
```

依赖继续保持：

```text
App -> Module -> BSP -> DriverLib
App -> System
Module peer communication -> Event/Snapshot only
```

## 4. 系统基础组件

### 4.1 微秒计时 `System/sys_time`

通过 SysConfig 新增 `PROFILER_US`，优先分配 `TIMG6`：

- BUSCLK 40 MHz。
- 预分频到 1 MHz。
- 16-bit free-running，无中断。
- 65.536 ms 回绕，使用无符号差值测量任务/ISR，足够覆盖所有允许的合作式步骤。

建议接口：

```c
int SysTime_Init(void);
int SysTime_GetCounterUs(uint16_t *counter_us);
int SysTime_GetElapsedUs(uint16_t start_us, uint16_t *elapsed_us);
int SysTime_GetMs(uint32_t *time_ms);
```

`AppTick_Get()` 暂时保留兼容，后续调用逐步迁移到 `SysTime_GetMs()`。所有 timeout 使用真实时间差，不再使用 service 调用次数。

### 4.2 调度器 `App/app_scheduler`

任务配置改为结构体，避免继续扩展参数：

```c
typedef struct {
    const char *name;
    AppTask_Func_t function;
    uint32_t period_ms;
    uint32_t phase_ms;
    uint16_t budget_us;
    AppTask_Criticality_t criticality;
    AppTask_FailurePolicy_t failure_policy;
} AppTask_Config_t;
```

`AppTask_Criticality_t` 固定为 `HARD -> CONTROL -> CONTROL_COMM -> SERVICE -> DIAGNOSTIC` 五级；同一等级保持注册顺序，避免运行期动态优先级造成不可复现的抖动。

调度语义：

- 初始化时建立 `base_tick = now + 1`，首次释放为 `base_tick + phase_ms`。
- 使用绝对 `next_release_ms`，禁止 `last_run = now` 造成相位漂移。
- 迟到任务最多执行一次，按周期计算 missed release，并直接推进到下一个未来释放点。
- 每次任务前后读取 `PROFILER_US`，记录 last/max WCET、budget overrun 和 deadline miss。
- 任一任务失败后仍继续检查后续任务，禁止 `break` 饿死后序任务。
- `ERR_BUSY` 等可恢复运行状态由 task adapter 转为正常结果或事件；“本轮无工作”统一返回 `ERR_OK`，不新增项目错误码。
- HARD、CONTROL、CONTROL_COMM 任务优先执行；窗口剩余不足时允许延后 SERVICE/DIAGNOSTIC，记录 per-task deferred count，HARD 任务不得因准入控制被跳过。
- 单轮任务加 ISR 干扰超过 800 us 时发布 `EVENT_SCHED_OVERLOAD`，但不得在过载路径同步打印日志。

失败策略至少包括：

```text
CONTINUE        记录一次错误，任务继续参与调度
DEGRADE         禁用非关键功能，发布降级事件
SAFE_STOP       请求 App 进入安全停车状态
LATCH_FAULT     锁存系统故障，只允许复位恢复
```

### 4.3 事件系统 `System/sys_event`

不分配动态内存。任务上下文与 ISR 使用独立入口，避免把多生产者并发错误地实现成无保护 SPSC ring。事件 payload 必须内联复制，禁止保存调用者指针。

建议约束：

- 任务上下文使用 32 槽固定 ring；合作式任务串行发布，`Event_Dispatch()` 在主循环中消费。
- 每个 ISR 事件源使用独立单生产者 mailbox，保存 ready、饱和计数和最新 32-bit value；同源事件合并但不静默丢失计数。
- ISR mailbox 不共享可竞争的 head；主循环快照/清除 mailbox 时只允许极短临界区，并将临界区计入 ISR 延迟预算。
- `Event_Dispatch(max_events)` 每次最多处理 8 个事件，避免事件风暴占满 1 ms 窗口。
- 任务队列满时返回 `ERR_BUSY` 并累计 per-source drop counter；不能覆盖安全事件。
- 安全事件使用独立 latch，确保队列满时仍可请求 `SAFE_STOP`。
- 回调只设置状态/命令，执行时间不超过 50 us。

建议接口：

```c
int Event_Init(void);
int Event_Publish(const Event_t *event);
int Event_PublishFromISR(Event_ID_t id, uint32_t value);
int Event_Subscribe(Event_ID_t id, Event_Callback_t callback);
int Event_Dispatch(uint8_t max_events);
int Event_GetStats(Event_Stats_t *stats);
```

### 4.4 健康监控与 watchdog

新增 `App/app_health` 和 `BSP/bsp_watchdog`：

- 每个关键任务成功完成后更新 heartbeat 和时间戳。
- `AppHealth_Service()` 每 10 ms 检查 IMU、循迹、控制、调度器和关键总线。
- 首先发布降级/安全停车事件；只有健康条件满足才调用 `BSP_Watchdog_Feed()`。
- watchdog 最后启用，建议初始窗口 100~250 ms，并提供 Debug 构建开关。
- 上电读取并记录 reset cause，区分 watchdog、brownout、NRST 和软件复位。

## 5. UART0 DMA 方案

TI 外设名称为 UART0；文档中的 USART 通讯统一落到该实例。

### 5.1 SysConfig 目标配置

建议将实例从 `VOFA` 重命名为 `DEBUG_UART`，生成宏仅由 BSP 使用：

| 项目 | 目标值 |
|---|---|
| Peripheral | UART0 |
| TX/RX | PA10/PA11，XDS110 backchannel |
| Format | 115200, 8-N-1, BUSCLK |
| FIFO | Enabled |
| TX FIFO trigger | TX FIFO is not full |
| TX DMA trigger | UART TX interrupt |
| TX DMA channel | DMA_CH0 |
| TX DMA mode | Block address -> fixed address, byte/byte |
| UART IRQ | DMA done on transmit + end of transmission |
| RX reservation | DMA_CH1，fixed address -> block address |

硬件跳线：J21/J22 保持 `[1:2]` 连接 XDS110。PA0/PA1 不再作为默认 UART，避免 J4 LED1 负载冲突。

DMA 通道预留：

```text
DMA_CH0  UART TX
DMA_CH1  UART RX / command channel
DMA_CH2  SPI1 RX (future; RX must start first)
DMA_CH3  SPI1 TX (future)
```

### 5.2 BSP UART TX engine

使用 1024-byte 静态 SPSC ring：

- `BSP_UART_SendAsync()` 把调用者数据复制进 ring 后立即返回，调用者可立即复用 buffer。
- 单次长度限制为 128 bytes，与现有 Debug buffer 一致。
- 主循环是 producer；UART ISR 只写完成 flag；`BSP_UART_Service()` 是 consumer/controller。
- DMA 只发送 ring 尾部到物理末端的连续片段；回绕部分下一次发送。
- DMA_DONE_TX 不能释放 buffer；只有 EOT 确认 shift register/FIFO 排空后才能推进 tail。
- queue full 返回 `ERR_BUSY`，累计 dropped message/byte，不等待空间。
- abort 必须屏蔽 UART IRQ、停 DMA、清 pending、重置索引，再恢复 controller。

建议接口：

```c
int BSP_UART_Init(void);
int BSP_UART_DeInit(void);
int BSP_UART_SelfTest(void);
int BSP_UART_SendAsync(const uint8_t *data, uint16_t length);
int BSP_UART_Service(void);
int BSP_UART_GetStatus(BSP_UART_Status_t *status);
int BSP_UART_Abort(void);
void BSP_UART_IRQHandler(void);
```

删除或停止使用 `BSP_UART_SendByte/SendBuffer/SendString` 的 blocking 语义。迁移期可保留同名包装，但内部必须只入队并立即返回。

### 5.3 Debug 层策略

- `Debug_Log/Debug_Printf` 只格式化并入队，不等待 DMA。
- ERROR/FATAL 入队失败时，把最后错误码、tag hash、timestamp 保存在 RAM fault snapshot；不阻塞重试。
- WARN 按 source 限频；INFO/DEBUG 队列紧张时允许丢弃。
- 禁止运行期 `%f` 文本 telemetry；高频数据使用定点 CSV 或二进制帧。
- 提供 counters：queued、sent、dropped、high-watermark、DMA error、abort。

### 5.4 RX DMA 预留

TX DMA 是消除当前锁死路径的必做项。RX DMA 在状态机命令/调参协议确定后启用：

- DMA_CH1，建议双 64-byte ping-pong buffer。
- DMA_DONE_RX 只切换 buffer/设置 ready flag。
- `Module/comm` 在任务上下文完成帧边界、长度、CRC 和命令解析。
- 未定义协议前不得让 RX 数据直接改变 App 状态或执行电机命令。

## 6. 其他外设非阻塞收敛

### 6.1 BMI088 SPI

最终目标是 `BSP_SPI_TransferAsync()` + SPI1 RX/TX DMA：

- 固定 4 项 transaction queue，事务包含 device、TX/RX buffer、length、deadline。
- BSP 管理 CS，调用者不得跨 tick 手工保持 CS。
- 先使能 RX DMA，再使能 TX DMA。
- IMU 改为 `REQUEST_ACCEL -> WAIT_ACCEL -> REQUEST_GYRO -> WAIT_GYRO -> PUBLISH` 状态机。
- 初始化中的 1 ms/450 us/10 us 等待改为时间戳状态，不使用 `delay_cycles`。
- 任何 timeout 都释放 CS、abort DMA、发布 IMU fault，不能卡住调度器。

在 SPI DMA 完成前，可先加有界 polling timeout 作为过渡保护，但它不算最终验收通过。

### 6.2 OLED I2C

- 保留当前 page 异步状态机。
- timeout 改用 `SysTime_GetMs()` 绝对时间。
- BSP 增加 owner/token，只有事务 owner 可 abort controller。
- abort/reset 时屏蔽 I2C IRQ并清 pending，避免 terminal state 回写竞争。
- 后续 I2C 模块通过同一静态 transaction queue 共享总线。

### 6.3 CAN

- `BUS_OFF/RECOVERING` 作为状态和事件，不作为调度器任务连续失败。
- service 始终有界处理 RX/TX，恢复期间返回 `ERR_OK` 并通过 status/event 报告通讯丢失。
- 电机在线状态由 `AppHealth` 判断；CAN 恢复不等于执行器已安全恢复。
- RX/TX queue full 产生计数和事件，不同步打印。

### 6.4 循迹 ADC

- 服务周期从 1 ms 调整为与完整帧一致的 2 ms，减少重复快照和 IRQ 屏蔽。
- timeout 使用真实毫秒时间戳。
- 双缓冲快照优先改为 sequence-before/copy/sequence-after 重试，避免屏蔽 4 kHz ADC IRQ。
- ISR 用 GPIO pulse 实测，确认含 MUX 切换仍小于 5 us。

## 7. 赛题状态机骨架

### 7.1 系统状态

```c
typedef enum {
    APP_STATE_BOOT = 0,
    APP_STATE_SELF_TEST,
    APP_STATE_STANDBY,
    APP_STATE_ARMED,
    APP_STATE_RUNNING,
    APP_STATE_DEGRADED,
    APP_STATE_SAFE_STOP,
    APP_STATE_FAULT,
} App_State_t;
```

职责：

- `BOOT`：只完成分层初始化，不执行策略。
- `SELF_TEST`：等待异步自检结果，区分关键/非关键模块。
- `STANDBY`：输出保持安全值，允许参数加载和传感器预热。
- `ARMED`：检查启动条件，不直接启动执行器。
- `RUNNING`：调用可替换 `AppStrategy_Step()` 生成命令。
- `DEGRADED`：关闭非关键功能，保留可安全运行的最小集合。
- `SAFE_STOP`：立即请求执行器安全输出，并等待确认。
- `FAULT`：锁存关键故障，只允许明确复位流程恢复。

### 7.2 状态机约束

- `AppFsm_Service()` 每 5 ms 调用，单次只处理有限事件并执行一次 transition。
- transition action 不访问 DriverLib/BSP，只更新 App command 或调用 Module API。
- 赛题逻辑放在 `App/app_strategy.c/.h`，不得向 FSM 添加赛题专属硬件调用。
- 传感器通过带 timestamp/sequence 的 `App_Snapshot_t` 输入策略。
- 策略输出统一为 `App_Command_t`，由 command gateway 校验范围、状态和安全互锁。
- 任意状态都接受 `EVENT_EMERGENCY_STOP`，直接转 `SAFE_STOP`。

建议文件边界：

```text
App/app_fsm.c/.h          系统状态与 transition table
App/app_strategy.c/.h     可替换赛题策略
App/app_snapshot.c/.h     一致性传感器快照
App/app_command.c/.h      命令校验与安全互锁
App/app_health.c/.h       heartbeat、降级和 watchdog gate
System/sys_event.c/.h     固定事件队列
System/sys_time.c/.h      ms/us 时间与 WCET 测量
```

`main.c` 最终只保留：SysConfig 初始化、分层初始化、任务注册、主循环；目标小于 150 行。

## 8. 建议任务表

以下 budget 是首轮目标，不是已证明结果。实测 WCET 后应设置为 `max_observed * 1.3`，并重新做窗口分析。

| Task | Period | Phase | Initial budget | Criticality |
|---|---:|---:|---:|---|
| UART_Service | 1 ms | 0 ms | 30 us | DIAGNOSTIC |
| OLED_Service | 1 ms | 0 ms | 60 us | SERVICE |
| CAN_Service | 1 ms | 0 ms | 120 us | CONTROL_COMM |
| Event_Dispatch | 1 ms | 0 ms | 60 us | HARD |
| LineSensor | 2 ms | 0 ms | 100 us | CONTROL |
| IMU_Read+Attitude | 2 ms | 1 ms | 250 us | CONTROL |
| App_FSM | 5 ms | 2 ms | 100 us | HARD |
| App_Control | 10 ms | 3 ms | 200 us | HARD |
| App_Health | 10 ms | 4 ms | 100 us | HARD |
| Telemetry enqueue | 50 ms | 35 ms | 100 us | DIAGNOSTIC |
| OLED_RenderStep | 20 ms | 15 ms | 100 us | DIAGNOSTIC |
| IMU_Temperature | 1000 ms | 500 ms | 150 us | SERVICE |

OLED 渲染按页/区域拆成增量步骤，单次只更新一份 staging buffer，完整画面允许跨多个周期生成。同为 1 ms 的 service 无法通过毫秒 phase 分散，因此它们必须很短，并由 800 us 窗口门槛保护。未来电机闭环不得作为普通 1 ms service 堆入该列表；应根据控制频率使用专用 timer ISR 或单独调度域。

## 9. IRQ 优先级规划

ARM 数值越小优先级越高。具体可用级数在实施时由器件/CMSIS 验证。

```text
Priority 0  紧急停止、未来电机保护/控制 ISR
Priority 1  循迹 ADC、关键传感器 data-ready
Priority 2  1 ms tick、SPI/I2C/CAN 完成
Priority 3  UART DMA、OLED/诊断通讯
```

规则：

- 所有 IRQ 在初始化时显式设置优先级。
- ISR 不格式化、不调用 Debug、不做浮点、不循环 drain 大队列。
- 每个 ISR 都增加可选测量 GPIO 或 profiler 统计。
- DMA/UART 低优先级不能阻止安全/采样 ISR。

## 10. 分阶段实施与回滚

### Phase 0：冻结基线

变更：仅文档/测试基线。

- 创建 `feat/system-multi-module-runtime`。
- CCS 完整构建，记录 Flash/SRAM、SysConfig 0 error/0 warning。
- 保存当前单模块和联合运行结果。

验收：无源码行为变化，可单提交回滚。

### Phase 1：UART TX DMA

变更：`empty.syscfg`、`BSP/bsp_uart.*`、`System/sys_debug.*`、`isr.c`、UART 测试。

- UART0 迁移 PA10/PA11，启用 FIFO、DMA_CH0 和 EOT/DMA done IRQ。
- 实现 ring、异步 send、service、status、abort。
- 删除所有运行期 blocking UART 调用。

验收：连续高频日志 10 分钟，调度 `tick_missed` 不增长；queue full 在有界时间返回；拔掉接收端不会锁死。

建议提交：`重构(bsp): 将调试串口迁移到DMA发送`

### Phase 2：时间基准与调度器

变更：`empty.syscfg`、`System/sys_time.*`、`App/app_scheduler.*`、scheduler tests。

- 新增 TIMG6 1 MHz profiler。
- 实现 phase、绝对 release、WCET、deadline、criticality 和 failure policy。
- 删除故障后的后序任务 starvation。

验收：host/mock 测试覆盖 wrap、late release、missed period、budget overrun、故障隔离；硬件测得每任务 max WCET。

建议提交：`重构(app): 实现可测量的时间触发调度`

### Phase 3：事件、FSM 与健康监控骨架

变更：`System/sys_event.*`、`App/app_fsm.*`、`App/app_health.*`、`App/app_snapshot.*`、`App/app_command.*`、精简 `main.c`。

- 先搭骨架，不加入赛题专属策略。
- 用事件替代跨模块错误直接传播。
- SAFE_STOP 与 fault latch 测试优先于 RUNNING 策略。

验收：完整 transition table 单元测试；任意关键故障都能在一个 FSM 周期内进入 SAFE_STOP；事件队列满仍保留安全 latch。

建议提交：`新功能(app): 搭建事件驱动赛题状态机`

### Phase 4：SPI/IMU 异步化

变更：SysConfig SPI DMA、`BSP/bsp_spi.*`、`Module/imu.*`、IMU tests。

- DMA_CH2/CH3 异步事务。
- 初始化和采样全部状态机化。
- 清除所有 `DL_SPI_*Blocking` 与 `delay_cycles` 路径。

验收：断开 BMI088、强制 BUSY/timeout 时调度器继续运行，循迹和 SAFE_STOP 不受影响。

建议提交：`重构(driver): 将BMI088改为异步SPI事务`

### Phase 5：I2C/CAN/循迹故障隔离

- I2C owner、绝对 timeout、atomic abort。
- CAN bus-off 事件化，不触发调度 starvation。
- 循迹 lock-free snapshot 和真实时间 stale 检测。

验收：I2C NACK、CAN bus-off、ADC overflow 同时注入时，关键任务继续执行且故障计数正确。

建议提交：`修复(system): 隔离外设故障传播路径`

### Phase 6：watchdog 与全模块压力测试

变更：SysConfig WWDT、`BSP/bsp_watchdog.*`、health integration、测试文档。

- 只在所有关键 heartbeat 健康时喂狗。
- 全功能启用：CAN、UART DMA、OLED、IMU、姿态、循迹、FSM。

验收：30 分钟零非预期 reset、零 tick miss、零循迹 dropped frame；故意卡住关键 task 后进入 SAFE_STOP，并最终由 watchdog 恢复。

建议提交：`新功能(system): 增加运行健康监控与看门狗`

## 11. 测试矩阵

### 静态/构建

- CCS Project MCP Debug 完整构建，零警告。
- 补充 `-Wextra` 等效检查。
- 扫描 blocking DriverLib、busy-wait、运行期 `delay_cycles`、ISR Debug/float。
- 检查函数 <= 60 行、文件 <= 500 行、返回值全部处理。

### 单元/模拟

- Scheduler：phase、wrap、overrun、skip、fault isolation。
- Event：FIFO order、queue full、安全 latch、ISR/main producer。
- UART ring：wrap、full、partial DMA、EOT、abort、并发 enqueue。
- FSM：每条合法/非法 transition、critical fault、recovery gate。
- Health：heartbeat stale、模块降级、watchdog feed gate。

### 硬件

- GPIO pulse/1 MHz timer 测量所有 ISR 和 task WCET。
- UART 115200 持续饱和，确认 CPU 不随发送字节数线性占用。
- CAN bus-off、OLED NACK、I2C bus busy、BMI088 断开、ADC overflow 故障注入。
- 同时旋转 IMU、移动循迹目标、刷新 OLED、发送 CAN 和 UART telemetry。
- 记录 scheduler max WCET、deadline miss、event drop、UART high-watermark、各总线 fault counter。

## 12. 最终验收门槛

- 所有 ISR max <= 5 us。
- 1 ms 窗口 worst case <= 800 us。
- 每个 task WCET <= budget，budget 至少比实测最大值高 30%。
- 全功能 30 分钟：`tick_missed == 0`，关键 event drop == 0，循迹 dropped frame 不增长。
- UART/CAN/I2C/SPI 任一单点故障不会阻塞主循环。
- 非关键模块故障进入 DEGRADED；关键传感/控制故障在 5 ms 内请求 SAFE_STOP。
- watchdog 不在健康系统误复位，并能恢复人工注入的主循环锁死。
- `main.c` 小于 150 行，赛题策略可替换且不修改 BSP/System。

## 13. 明确不做

- 不在一次提交中同时重写调度器、UART、SPI 和 FSM。
- 不用增加 baud rate 掩盖 blocking 设计。
- 不把 DMA_DONE 当作 UART 物理发送完成。
- 不在 ISR 中启动复杂解析、日志格式化或状态机 transition。
- 不让 watchdog 掩盖未修复的死锁；watchdog 必须最后启用。
- 不在赛题策略中直接调用 BSP/DriverLib。
