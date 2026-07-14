# 感为无 MCU 八路灰度传感器适配计划

> 状态：调研与实施前确认完成，可进入开发
> 目标平台：MSPM0G3507 / LP-MSPM0G3507
> 传感器：感为 Rev V2.2 无 MCU 基础款，74HC4051 八选一模拟输出
> 范围：本文件只定义适配方案和验收标准，不代表已完成固件或 SysConfig 修改

## 1. 结论摘要

本传感器不是八路独立数字 GPIO，也不是带 MCU 的 I2C/串行型号。它通过
`AD2:AD0` 选择 CH1～CH8，并从单个 `OUT` 引脚输出对应通道的模拟电压。
现有引脚规划与手册一致，可按以下方式接入：

| 传感器端 | MSPM0G3507 | 方向 | 用途 |
|---|---|---|---|
| `GND` | 系统 GND | 电源 | 必须与 MCU 共地 |
| `+5V` | 独立、稳定的 5 V 弱电源 | 电源 | 预留至少 150 mA，不与电机/舵机直接共用噪声电源 |
| `OUT` | PA25 / ADC0 A2 | 传感器 → MCU | 12 位模拟采样 |
| `EN` | 保持低电平使能，不分配 MCU GPIO | — | 可利用内部 10 kΩ 下拉悬空使能；高电平会切断整板电源 |
| `AD2` | PB1 | MCU → 传感器 | 通道地址 bit2 |
| `AD1` | PA28 | MCU → 传感器 | 通道地址 bit1 |
| `AD0` | PA31 | MCU → 传感器 | 通道地址 bit0 |
| `ERR` | 初版不接 | 传感器 → MCU | 可选故障输入，后续有明确需求再分配 GPIO |

推荐实现“定时器事件触发 ADC + ADC ISR 切换下一通道”的连续扫描器：

1. 初始化时选择 CH1。
2. 周期定时器通过事件系统触发一次 ADC，不进入定时器 ISR。
3. ADC ISR 读取当前通道，写入后台帧缓冲。
4. ADC ISR 立即设置下一通道地址并重新使能单次转换。
5. 下一次定时器事件到来前，74HC4051 有完整通道周期完成建立。
6. CH8 完成后交换双缓冲并递增帧序号，Module 在调度上下文处理完整帧。

该方案没有忙等待，通道时序固定，ISR 只做采样、换址、换缓冲，符合项目约束。

## 2. 已核实的硬件事实

### 2.1 手册参数

| 项目 | 手册数据 | 对设计的影响 |
|---|---:|---|
| 工作电压 | 5～12 V，典型 5 V | 使用稳定 5 V 供电，不由 GPIO 供电 |
| 工作电流 | 5 V 时典型 120 mA，最大 130 mA | 电源能力至少 150 mA，并留瞬态余量 |
| 基础款响应时间 | 典型 1 ms，范围 0.9～1.5 ms | 初始完整帧率按 500～1000 Hz 评估，不盲目追求更高采样率 |
| 检测高度 | 4～100 mm，典型 20 mm | 初次标定从约 20 mm 开始，固定安装高度后再标定 |
| 探头中心距 | 约 12 mm | 可用物理位置 `-42,-30,-18,-6,6,18,30,42 mm` 做质心 |
| 通道选择 | `AD2:AD0 = 000～111` | 依次对应 CH1～CH8 |
| 模拟输出 | 74HC4051 `OUT` | 只能接 ADC，不能配置为数字输出 |

正视传感器板面时 CH1 在左、CH8 在右；用户确认装车后 CH1 位于车辆前进方向左侧。
软件按 CH1→CH8 对应车辆左→右处理，上板时仍通过“逐个遮挡探头”测试复核接线。

### 2.2 上电前硬门禁

手册板图标明 `OUT` 电平为 3.3 V、兼容 5.0 V，但没有给出绝对最大输出电压和上电瞬态。
在第一次把 `OUT` 接到 PA25 前必须完成：

1. 传感器单独供电，万用表确认 5 V 电源稳定且极性正确。
2. 分别在白底、线路、悬空和启动瞬态下测量 `OUT` 最大/最小电压。
3. 确认 `OUT` 全工况不超过 MSPM0 ADC 输入允许范围。
4. 若超限或瞬态不可控，先完成模拟限压/分压方案评审，不得直接接 MCU。
5. 确认电机启停时传感器 5 V 和 `OUT` 无危险尖峰。

## 3. 适配边界与分层

```text
App / 后续循迹策略
  └─ LineSensor_GetData()
       └─ Module/line_sensor.c
            ├─ 标定、归一化、滞回、位置解算、失线判定
            └─ BSP_LineSensor_GetFrame()
                 └─ BSP/bsp_line_sensor.c
                      ├─ ADC0 A2 单次转换
                      ├─ PA31/PA28/PB1 地址输出
                      └─ 周期定时器事件触发
```

- App 可以调用 LineSensor Module，不允许其他 Module 直接调用 LineSensor。
- Module 不得包含任何 `DL_xxx` 调用或 SysConfig 生成类型。
- BSP 负责硬件扫描和完整原始帧，不承担标定、滤波和循迹策略。
- 当前工程没有可用的 `sys_event` 实现；首版由 App 周期任务主动读取 Module 数据。
- 后续若 Motor 等同层模块需要数据，由 App 编排或在 `sys_event` 落地后发布事件，不能直接互调。

## 4. 新增接口提案

用户已于 2026-07-14 批准新增专用 Line Sensor BSP 接口，下列接口作为实施基线。

### 4.1 BSP 接口提案

建议新增 `BSP/bsp_line_sensor.h/.c`，避免把 ADC 和 4051 细节泄露给 Module：

| 接口 | 职责 |
|---|---|
| `BSP_LineSensor_Init()` | 清状态、选择 CH1、使能 ADC IRQ、启动扫描定时器 |
| `BSP_LineSensor_DeInit()` | 停止定时器和 ADC、清帧状态、地址回到 CH1 |
| `BSP_LineSensor_SelfTest()` | 检查 ADC/定时器状态和帧序号是否推进 |
| `BSP_LineSensor_GetFrame()` | 原子取得最近完整的 `uint16_t raw[8]`、序号和故障位 |
| `BSP_LineSensor_IRQHandler()` | ADC 回调：读结果、换址、换缓冲、重新使能转换 |

数据帧至少包含：

- `raw[8]`：CH1～CH8 的 12 位原始 ADC 值；
- `sequence`：每完成一帧递增，用于检测重复帧或丢帧；
- `fault_flags`：ADC overflow、trigger overflow、帧覆盖等硬件故障。

BSP 使用双缓冲索引交换，禁止 Module 读到一半新、一半旧的撕裂帧。ISR 不做数组复制、
归一化、除法、日志或浮点运算。首版不在 BSP 反向依赖系统 tick；Module 通过序号差累计
`dropped_frames`，时间戳如后续控制策略确有需要，由 App 在读取数据时附加。

### 4.2 Module 接口提案

建议新增 `Module/line_sensor.h/.c`：

| 接口 | 职责 |
|---|---|
| `LineSensor_Init()` | 初始化模块状态和标定参数 |
| `LineSensor_DeInit()` | 清数据并进入未初始化状态 |
| `LineSensor_SelfTest()` | 检查标定有效性和原始帧新鲜度，可在未拿到首帧时返回 `ERR_BUSY` |
| `LineSensor_Service()` | 拉取一帧，执行整数算法并更新公开快照 |
| `LineSensor_GetData()` | 返回最新处理结果；未初始化、无新鲜数据分别返回错误 |
| `LineSensor_StartCalibration()` | 启动背景面或线路面的非阻塞采样 |
| `LineSensor_GetCalibrationState()` | 查询采集进度、结果和失败原因 |
| `LineSensor_SetCalibration()` | 注入已经审核的 8 路标定参数，便于测试与调参 |

调试阶段标定值保存在 RAM；完成实车测试后，将最终 8 路白底/黑线标定值写入
`config_params.h` 作为编译期配置。当前阶段不实现 Flash 掉电保存，需要时另行立项。

## 5. SysConfig 工作包

`.syscfg` 只能通过 SysConfig MCP 修改，不能直接编辑。实施时建议创建以下逻辑实例名：

### 5.1 GPIO

- GPIO 组：`LINE_SENSOR_MUX`
- `AD0`：PA31，推挽输出，初始低；
- `AD1`：PA28，推挽输出，初始低；
- `AD2`：PB1，推挽输出，初始低；
- 使用每个 pin 的独立 `_PORT/_PIN` 宏，因为 GPIO 组跨 GPIOA/GPIOB；
- 不启用 GPIO 中断、不启用内部上下拉。

### 5.2 ADC

- 实例：`LINE_SENSOR_ADC`；
- 外设：ADC0；输入：A2 / PA25；
- 分辨率：12 位，无符号；参考：VDDA；
- 单通道、单次转换、repeat mode 关闭；
- 触发源：事件；结果：MEM0；
- 使能 MEM0 result loaded、overflow、trigger overflow 中断；
- 采样时间先采用保守值，上板后根据 4051 建立波形和相邻通道串扰缩短；
- ADC ISR 读取后显式重新使能下一次转换，防止只采到首帧。

### 5.3 扫描定时器

- 实例：`LINE_SENSOR_SCAN_TIMER`；
- 周期模式，仅开启事件发布，不开启 CPU 中断；
- 事件发布通道连接 `LINE_SENSOR_ADC` 的事件订阅通道；
- 不复用现有 `SYS1MS`，避免改变全工程 tick；
- 具体 TIMA/TIMG 实例必须在实施时用 SysConfig 重新审计，避开电机 PWM、舵机、编码器和现有外设；
- 初始目标完整帧率 500 Hz，对应 ADC 触发频率 4 kHz、通道周期 250 µs；
- 若实测响应和 CPU 预算允许，再提升到完整帧 1 kHz、ADC 触发 8 kHz。

## 6. 采样状态机

```text
Init: current_channel=CH1, address=000
          │
          ▼
Timer event ──硬件触发──> ADC conversion
                              │
                              ▼
ADC ISR: 保存 raw[current_channel]
         检查 overflow
         current_channel++
         设置下一地址
         重新使能单次转换
         CH8 完成时交换双缓冲、sequence++
```

关键时序原则：

- 地址在上一通道 ADC 完成后立即切换，因此下一次触发前有 250 µs（500 Hz 帧率）建立时间；
- 不用 `delay_ms()`、忙等待或在 ISR 内计时；
- CH1 到 CH8 的时间偏斜在 500 Hz 帧率下约 1.75 ms，在 1 kHz 下约 0.875 ms；
- 若实车高速变化导致偏斜不可接受，优先提高帧率，而不是在 Module 猜测补偿；
- ISR 目标小于 5 µs，必须用 GPIO 原子 set/clear，并通过上板测量确认。

## 7. 数据处理算法

### 7.1 标定有效性

每个通道分别保存 `background[i]` 和 `line[i]`，不假定黑色一定比白色 ADC 大：

- 标定过程分别在背景面、线路面采集固定数量完整帧；
- 每路使用中位数或截尾均值抑制偶发噪声；
- `abs(line[i] - background[i])` 必须明显大于噪声峰峰值；
- 建议门禁为对比跨度至少达到该通道噪声峰峰值的 8 倍；
- 不满足门禁的通道标记为 calibration fault，不静默参与位置计算。

安装高度、传感器角度、赛道材质或光源颜色变化后必须重新标定。

### 7.2 归一化

使用有符号整数计算，把背景统一映射为 0、线路统一映射为 1000：

```text
normalized[i] = clamp(
    (raw[i] - background[i]) * 1000 / (line[i] - background[i]),
    0, 1000)
```

实现必须先检查分母和标定状态，乘法使用至少 32 位有符号类型，避免方向和溢出错误。

### 7.3 滞回数字量

手册给出的两个阈值位于黑白标定值的 1/3 和 2/3。归一化后可统一为：

- 当前为背景：`normalized >= 667` 才切换为线路；
- 当前为线路：`normalized <= 333` 才切换为背景；
- 中间区保持上一状态，避免阈值附近抖动；
- 8 路状态打包为 `digital_mask`，bit0 对应逻辑最左通道。

阈值必须放入 `config_params.h`，上板后可根据赛道噪声调整，不能散落硬编码。

### 7.4 位置误差

首版使用归一化强度的加权质心，物理坐标单位为 0.1 mm：

```text
channel_position = {-420,-300,-180,-60,60,180,300,420}
position = sum(normalized[i] * channel_position[i]) / sum(normalized[i])
```

- `0` 表示传感器中心与线中心重合；
- 负/正方向由装车方向确认，必要时通过通道反转配置修正；
- 总强度过低时输出 `LINE_SENSOR_STATUS_LOST`，不能沿用一个看似有效的新位置；
- 多路大面积同时激活时标记 `WIDE_LINE/INTERSECTION`，由 App 策略决定直行、减速或识别路口；
- 可以保留最近一次有效位置用于短时恢复，但必须同时返回 `LOST` 状态，禁止掩盖失线。

### 7.5 公开数据

`LineSensor_Data_t` 建议包含：

- `raw[8]`、`normalized[8]`；
- `digital_mask`、`active_count`；
- `position_0p1_mm`；
- `status`：VALID、LOST、WIDE_LINE、CALIBRATION_INVALID、STALE、HARDWARE_FAULT；
- `sequence`、`dropped_frames`。

## 8. App 集成

### 8.1 初期验证任务

- 在 `initialize_sensor_stack()` 中按 BSP → Module → SelfTest 顺序初始化；
- 在调度器注册 `LineSensor_Service`，初始周期 1 ms、预算 100 µs；
- 调试日志任务单独限频到 20～50 Hz，禁止每帧打印 8 路数据；
- `LINE_SENSOR_BOOT_CALIBRATION_TARGET=1/2` 分别采白底/黑线 64 帧，并输出 `B1=...`/`L1=...` 八条短记录；
- 默认值 0 为正式扫描模式，稳定参数回填 `config_params.h` 后开启编译期标定；
- OLED 如需显示，只显示状态、位置和简化条形图，不从 OLED Module 直接调用 LineSensor；
- 当前 AppScheduler 已使用 6/16 个槽位，新增服务和低频调试任务仍在容量内。

### 8.2 后续控制闭环

传感器适配验收通过后，再单独开发循迹策略：

- App 获取 `position_0p1_mm` 和状态；
- App 根据速度安排 P/PD/PID 或前馈控制；
- LOST、WIDE_LINE、STALE 必须进入明确状态机分支；
- Motor Module 不直接调用 LineSensor Module；
- 传感器数据频率、控制周期和电机 PWM 周期分别设计，不强行共用同一任务。

## 9. 分阶段实施与退出条件

### 阶段 0：硬件与接口确认

工作：

- 完成 `OUT` 电压和电源噪声测量；
- 确认 CH1 的物理左右方向；
- 确认初始目标完整帧率（建议先 500 Hz）；
- 已批准新增 `bsp_line_sensor` 接口；
- `EN` 保持低有效使能且不分配 MCU GPIO，`ERR` 不接。

退出条件：所有硬门禁有记录，未决项不会改变接口或损坏硬件。

### 阶段 1：SysConfig 与 BSP 原始采样

工作：

- 通过 SysConfig MCP 新增 GPIO、ADC、定时器事件链；
- 实现 BSP 生命周期、O(1) 双缓冲交换、帧序号和 ADC ISR；
- 在 `isr.c` 增加唯一 ADC 中断入口；
- 更新接线和 SysConfig 实例文档。

退出条件：CH1～CH8 逐个遮挡时只影响对应数组元素；持续运行无 ADC overflow/trigger overflow。

### 阶段 2：Module 标定与算法

工作：

- 实现非阻塞双表面标定；
- 实现方向无关归一化、滞回和质心；
- 实现 LOST/WIDE/STALE/FAULT 状态；
- 添加 `Test/test_line_sensor.c`，纯算法部分不依赖硬件。

退出条件：测试覆盖正常、反向极性、边界、失线、宽线、无效标定和通道反转。

### 阶段 3：App 观测集成

工作：

- 注册 1 ms Service 任务和限频调试任务；
- 输出原始值、归一化值、mask、位置、状态和帧率；
- 可选接入 OLED 只读展示；
- 统计 ISR、任务预算、丢帧和调度器 overrun。

退出条件：连续运行 30 分钟无新调度 overrun、无帧停滞、无异常复位。

### 阶段 4：实车环境验证

工作：

- 在背景、直线、曲线、交叉、失线、坡道上采集数据；
- 分别测试电机关闭、恒速、急加减速时的噪声；
- 比较 500 Hz 与 1 kHz 的位置抖动、时间偏斜和 CPU 占用；
- 固化安装高度、阈值、最小总强度和宽线判据。

退出条件：位置随横向移动单调，状态判定稳定，电机瞬态不造成危险电压或持续误判。

### 阶段 5：循迹策略接入

工作：在独立任务中完成控制策略、异常状态处理和速度分档，不属于传感器 BSP/Module。

退出条件：低速闭环、加减速、弯道、失线恢复和路口策略分别验收。

## 10. 测试矩阵

### 10.1 静态与构建

- Module/App 不出现 `DL_`；
- 所有 ISR 仅位于 `isr.c`，BSP 中只保留 IRQ callback；
- 无 `delay_ms`、忙等待、`printf/sprintf`、浮点 ISR；
- 新函数参数不超过 5 个、函数不超过 60 行、文件不超过 500 行；
- 所有返回值被检查或显式 `(void)`；
- 使用 CCS `buildProject` 构建，禁止直接运行 gmake。

### 10.2 算法测试

| 场景 | 期望 |
|---|---|
| `line > background` | 归一化方向正确，线路接近 1000 |
| `line < background` | 归一化仍然正确 |
| 标定跨度为 0/过小 | 返回 calibration invalid，不除零 |
| 输入超出标定范围 | 安全限幅到 0～1000 |
| 阈值附近往返 | 滞回保持，不频繁翻转 |
| 仅 CH4/CH5 在线 | 位置接近 0 |
| 线路从 CH1 移到 CH8 | 位置严格单调 |
| 全背景 | LOST |
| 多数通道高强度 | WIDE_LINE/INTERSECTION |
| 帧序号不变超过门限 | STALE |

### 10.3 上板测试

- DMM/示波器确认供电和 `OUT` 电压安全；
- 逐通道遮挡验证地址位与 CH 编号；
- 记录每路背景/线路均值、噪声峰峰值、对比跨度；
- 地址切换后观察 `OUT`，确认 250 µs 建立时间有足够余量；
- 测量 ADC ISR 最大执行时间小于 5 µs；
- 500 Hz 完整帧率下无丢帧，1 kHz 作为性能升级项；
- 电机急启停后无 ADC 饱和、故障锁死或连续误判；
- 重新调整高度后，旧标定必须能被流程明确判为需要重做。

## 11. 主要风险与控制措施

| 风险 | 影响 | 控制措施 |
|---|---|---|
| `OUT` 绝对电压未在手册量化 | 损坏 ADC 或读数饱和 | 接 MCU 前实测，超限先做模拟保护评审 |
| 5 V 与电机共源噪声 | 误判、复位、器件损坏 | 弱电独立稳压、共地、示波器验证瞬态 |
| 安装高度/俯仰变化 | 标定漂移 | 刚性安装；高度变化强制重标定 |
| 通道物理方向装反 | 控制方向相反 | 单通道遮挡确认；支持逻辑通道反转 |
| 4051 建立时间未知 | 相邻通道串扰 | 先用 250 µs 通道周期，上板观察后再提速 |
| 定时器资源与后续电机冲突 | SysConfig 无法集成 | 实施时重新资源审计，不预先硬编码实例 |
| 当前没有事件系统 | 同层通信不完整 | 首版由 App 获取数据；不允许 Module 互调 |
| `EN` 未接 | 软件无法断电重启传感器 | 初版接受并记录；需要电源控制时另分配 GPIO |
| `ERR` 未接 | 无法直接读取板载错误状态 | 先以 ADC 轨到轨/标定异常诊断；需求明确后再接 |

## 12. 用户确认的实施基线

用户于 2026-07-14 确认：

1. 批准新增专用 `BSP/bsp_line_sensor.h/.c` 接口；
2. `EN` 保持低有效使能，不分配 MCU GPIO，`ERR` 不接；
3. 初始完整帧率固定为 500 Hz，1 kHz 仅作为后续性能评估项；
4. CH1 位于车辆前进方向左侧，CH8 位于右侧；
5. 标定参数先在 RAM 中测试，稳定后写入 `config_params.h`，暂不实现掉电保存；
6. 赛道为白底黑线，归一化定义为白底 0、黑线 1000。

## 13. 依据

- `F:/下载/感为无MCU八路灰度传感器手册.pdf`：产品参数、接口、真值表、安装、标定和滞回公式；
- `.planning/2026-07-13-pin-assignment-review/findings.md`：既有巡线引脚规划和全局资源审计；
- `D:/TICCS/ccs/theia/resources/ai/sdks/MSPM0-SDK/AGENTS.md`；
- `D:/TICCS/ccs/theia/resources/ai/sdks/MSPM0-SDK/peripherals/ADC.md`；
- `D:/TICCS/ccs/theia/resources/ai/sdks/MSPM0-SDK/peripherals/GPIO.md`；
- `D:/TICCS/ccs/theia/resources/ai/sdks/MSPM0-SDK/peripherals/TIMER.md`；
- `D:/TICCS/ccs/theia/resources/ai/boards/LP-MSPM0G3507/AGENTS.md`；
- `Enpty/docs/CODING_STANDARD.md` 与当前工程 App/Module/BSP/System 实现。
