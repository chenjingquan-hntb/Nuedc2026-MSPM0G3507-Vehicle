# TB6612 适配后 OLED 失效审计报告

- **审计日期**：2026-07-25
- **审计对象**：`3519_Base`（MSPM0G3519SPMR）
- **审计范围**：TB6612 适配相关运行时集成、OLED/I2C 初始化与服务链路、SysConfig 引脚配置、调度器容量、启动失败处理、现有构建产物
- **审计方式**：静态代码与配置审计
- **未执行事项**：未修改固件、未修改 `empty.syscfg`、未重新构建、未连接调试器或串口、未进行示波器/逻辑分析仪测量

## 1. 结论摘要

### 1.1 主结论

OLED 不亮存在一个**确定性的、足以独立解释现象的软件集成缺陷**：

> 当前 DRIVE 配置实际启用 **17 个运行时任务**，但调度器最大容量固定为 **16 个**。TB6612 适配加入 `Motor` 任务后，第 17 个任务 `Strategy` 注册必然返回 `ERR_RANGE`，导致 `AppRuntime_Init()` 失败。`main()` 随后关闭中断并进入 `WFI`，主循环不再执行。OLED 的 SSD1306 初始化序列只会由周期性的 `Oled_Service()` 状态机发送，因此显示屏始终没有完成控制器初始化，表现为完全不亮。

该缺陷发生在运行期注册阶段，所以编译、链接和单模块测试可以全部成功，但烧录后整车运行时仍会在启动阶段停止。

### 1.2 根因等级

| 编号 | 等级 | 结论 | 状态 |
|---|---|---|---|
| OLED-01 | **P0 / 确定** | 有效任务数 17 超过调度器容量 16，运行时初始化必然失败 | 已定位 |
| OLED-02 | **P1 / 确定** | 启动失败路径无可观测输出，所有前置初始化错误都可能伪装成“OLED 不亮” | 已确认 |
| OLED-03 | **P1 / 设计缺口** | 缺少任务表容量的编译期断言与完整运行时集成测试 | 已确认 |
| OLED-04 | **P2 / 潜在风险** | 修复容量后，OLED 作为 SERVICE 任务仍需验证调度延后和 WCET 裕量 | 待实机验证 |
| OLED-05 | **P2 / 文档问题** | 引脚权威文档与当前 SysConfig/TB6612、编码器分配存在漂移 | 已发现 |

## 2. 确定性故障链路

```text
TB6612_HARDWARE_CONFIGURED = 1
        ↓
k_runtime_tasks 编译进 Motor 任务
        ↓
DRIVE 配置下有效任务总数 = 17
        ↓
APP_SCHEDULER_MAX_TASKS = 16
        ↓
注册第 17 个任务 Strategy 时 AppScheduler_Register() 返回 ERR_RANGE
        ↓
initialize_scheduler() 立即返回错误
        ↓
AppRuntime_Init() 返回 ERR_RANGE，G_runtime_initialized 不会置 true
        ↓
main() 执行 __disable_irq() + __WFI()，不进入运行时主循环
        ↓
Oled_Service() 从未运行
        ↓
OLED 停留在 OLED_STATE_POWERUP_WAIT，SSD1306 初始化序列未发送
        ↓
OLED 完全不亮
```

## 3. 根因证据

### 3.1 当前配置确实启用了 Motor 任务

`Config/config_board.h:66`：

```c
#define TB6612_HARDWARE_CONFIGURED       1U
```

`App/app_runtime.c:364-367` 在该宏非零时加入电机闭环服务任务：

```c
#if (TB6612_HARDWARE_CONFIGURED != 0U)
    {"Motor", AppMotorAdapter_Service, MOTOR_SPEED_CONTROL_PERIOD_MS, 8U, 120U,
     APP_TASK_CRITICALITY_CONTROL, APP_TASK_FAILURE_SAFE_STOP},
#endif
```

### 3.2 当前 DRIVE 配置激活 17 个任务

`Config/config_params.h:13-17` 将默认活动配置设为 `APP_PROFILE_DRIVE`；`Config/config_params.h:27-35` 规定 DRIVE 配置关闭 CAN、开启车辆状态遥测：

```c
#define APP_PROFILE_DRIVE                   0U
#define APP_ACTIVE_PROFILE                  APP_PROFILE_DRIVE

#if (APP_ACTIVE_PROFILE == APP_PROFILE_DRIVE_DUAL)
#define APP_CAN_ENABLED                     1U
#define APP_VEHICLE_STATUS_TELEMETRY_ENABLED 0U
#else
#define APP_CAN_ENABLED                     0U
#define APP_VEHICLE_STATUS_TELEMETRY_ENABLED 1U
#endif
```

结合 `App/app_runtime.c:328-373` 的条件编译，当前有效任务为：

| 注册序号 | 任务 | 是否启用 |
|---:|---|---|
| 1 | Event | 是 |
| 2 | FSM | 是 |
| 3 | Startup | 是 |
| 4 | Health | 是 |
| 5 | UART | 是 |
| 6 | IMU_Service | 是 |
| 7 | IMU | 是 |
| 8 | VehicleStatus | 是，DRIVE 配置启用 |
| 9 | IMU_Temp | 是 |
| 10 | OLED_Service | 是 |
| 11 | Button | 是 |
| 12 | Menu | 是 |
| — | CAN | 否，DRIVE 配置关闭 |
| 13 | Line | 是 |
| 14 | Encoder | 是 |
| 15 | Motor | 是，TB6612 已配置 |
| 16 | LineReport | 是 |
| 17 | Strategy | 是 |

因此有效任务数为 **17**。

补充说明：即使切换到当前的 DRIVE_DUAL 条件，`VehicleStatus` 会被 `CAN` 替代，任务总数仍为 17；只要 Motor 任务启用，容量问题仍然存在。

### 3.3 调度器容量固定为 16

`App/app_scheduler.h:18`：

```c
#define APP_SCHEDULER_MAX_TASKS          16U
```

`App/app_scheduler.c:197-200` 在任务数达到 16 后拒绝继续注册：

```c
if (!G_scheduler_initialized) return ERR_NOT_INIT;
if (G_scheduler_stats.task_count >= APP_SCHEDULER_MAX_TASKS) {
    return ERR_RANGE;
}
```

当注册顺序走到 `Strategy` 时，`task_count` 已经是 16，因此该分支必然成立。

### 3.4 注册错误会直接终止 AppRuntime 初始化

`App/app_runtime.c:374-386`：

```c
static int initialize_scheduler(void)
{
    uint8_t index;
    int ret = AppScheduler_Init();

    if (ret != ERR_OK) return ret;
    for (index = 0U;
         index < (uint8_t)(sizeof(k_runtime_tasks) / sizeof(k_runtime_tasks[0]));
         index++) {
        ret = AppScheduler_Register(&k_runtime_tasks[index]);
        if (ret != ERR_OK) return ret;
    }
    return ERR_OK;
}
```

`App/app_runtime.c:399-406`：

```c
ret = initialize_app_services();
if (ret != ERR_OK) return ret;
ret = initialize_hardware_modules();
if (ret != ERR_OK) return ret;
ret = initialize_scheduler();
if (ret != ERR_OK) return ret;
G_runtime_initialized = true;
```

因此 `ERR_RANGE` 会向上传递，且 `G_runtime_initialized` 不会置为 `true`。

### 3.5 main() 在错误路径关闭中断并永久停住

`main.c:67-74`：

```c
if (ret == ERR_OK) ret = APP_ACTIVE_RUNTIME_INIT();
if (ret != ERR_OK) {
    __disable_irq();
    __WFI();
    return ret;
}
while (1) {
    (void)APP_ACTIVE_RUNTIME_RUN_ONCE();
```

这意味着调度器注册失败后：

- 不进入 `APP_ACTIVE_RUNTIME_RUN_ONCE()`；
- 已注册的任务也不会被调度；
- 中断被关闭；
- 没有 LED、UART 或持久化错误码指出 `ERR_RANGE`。

### 3.6 Oled_Init() 本身不会发送完整初始化序列

`Module/oled.c:343-359` 中，`Oled_Init()` 只完成 I2C 自检、帧缓冲清理和软件状态初始化，并把状态设置为 `OLED_STATE_POWERUP_WAIT`：

```c
ret = BSP_I2C_SelfTest();
if (ret != ERR_OK) return ret;
ret = clear_frame_buffer();
if (ret != ERR_OK) return ret;
G_oled_initialized = true;
...
G_oled_state = OLED_STATE_POWERUP_WAIT;
return ERR_OK;
```

真正发送 SSD1306 初始化序列的逻辑位于 `Module/oled.c:460-476` 的 `Oled_Service()`：

```c
case OLED_STATE_POWERUP_WAIT:
    G_oled_wait_ticks++;
    if (G_oled_wait_ticks >= OLED_POWERUP_DELAY_TICKS) {
        G_oled_state = OLED_STATE_INIT_START;
    }
    return ERR_OK;
case OLED_STATE_INIT_START:
    return start_transfer(k_oled_init_sequence,
        (uint16_t)sizeof(k_oled_init_sequence), OLED_STATE_INIT_WAIT);
```

OLED 服务任务位于 `App/app_runtime.c:350-351`，周期为 `OLED_SERVICE_PERIOD_MS`。由于主循环根本没有开始，状态机不会从 `POWERUP_WAIT` 前进，也就不会发送初始化序列。

## 4. 为什么“构建成功”没有发现问题

最近构建产物：

- `Debug/3519_Base.out`：2026-07-24 19:35:40
- `Debug/3519_Base_build.log`：2026-07-24 19:35:41
- 构建日志末尾显示 `**** Build finished ****`

本问题属于**运行时容量检查失败**：任务表本身是合法的 C 数组，链接器也不会知道调度器只允许注册 16 个任务。因此：

- 编译器不会报数组越界；
- 链接器不会报符号错误；
- 单独的 OLED、Motor 或 Scheduler 单元测试可以通过；
- 只有完整运行时任务注册或实机启动才会触发。

当前代码没有类似以下编译期约束：

```c
_Static_assert(
    (sizeof(k_runtime_tasks) / sizeof(k_runtime_tasks[0]))
        <= APP_SCHEDULER_MAX_TASKS,
    "Runtime task table exceeds scheduler capacity");
```

## 5. 已排除项

### 5.1 未发现 OLED/I2C 源码被 TB6612 适配直接改坏

静态差异检查显示，下列文件相对当前暂存基线没有未暂存差异：

- `Module/oled.c`
- `Module/oled.h`
- `BSP/bsp_i2c.c`
- `BSP/bsp_i2c.h`

这不能替代实机 I2C 测量，但没有证据表明 TB6612 适配直接修改了 OLED 驱动或 I2C BSP。

### 5.2 未发现 OLED 与 TB6612 的 SysConfig 引脚冲突

当前 `empty.syscfg`：

- OLED/I2C1：SDA = PB3，SCL = PB2（`empty.syscfg:171-179`）
- TB6612 控制：AIN1 = PB17、AIN2 = PB18、BIN1 = PB19、BIN2 = PB20、STBY = PB4（`empty.syscfg:158-169`）
- TB6612 PWM：PWMA = PB12、PWMB = PB13（`empty.syscfg:235-240`）

生成文件 `Debug/ti_msp_dl_config.h:165-177` 仍配置：

- `OLEDI2C_INST = I2C1`
- 总线速率 = 400 kHz
- SDA = PB3
- SCL = PB2

生成的 TB6612 GPIO 初始化掩码位于 `Debug/ti_msp_dl_config.c:226-257`，只包含 PB17/PB18/PB19/PB20/PB4，没有包含 PB2/PB3。因此静态配置中未发现 GPIO 掩码误伤 OLED 引脚。

### 5.3 不是 OLED 任务未被写入任务表

`OLED_Service` 确实存在于任务表并排在第 10 个；问题不是“未注册 OLED”，而是整个 `AppRuntime_Init()` 因后续第 17 个任务失败，主循环完全不执行。

## 6. 次要风险与架构问题

### 6.1 P1：启动失败不可观测

当前任一初始化步骤失败后，`main()` 都直接关闭中断并进入 `WFI`。这会把以下不同故障统一表现成“整车无状态、OLED 不亮”：

- TB6612 或编码器初始化失败；
- IMU/SPI 初始化失败；
- OLED/I2C 自检失败；
- 调度器容量或参数失败；
- App 服务初始化失败。

特别是 `AppMotorAdapter_Init()` 位于 `Oled_Init()` 之前（`App/app_runtime.c:295-310`）。因此除本次确定的调度器溢出外，任何电机初始化错误也能在 OLED 初始化前阻断启动。当前静态审计未发现其必然失败条件，但错误路径缺乏诊断能力。

### 6.2 P1：缺少集成级容量保护

新增任务只需在 `k_runtime_tasks` 中增加一项，而调度器容量在另一个文件维护，没有静态关联。该设计极易在功能扩展时再次回归。

应同时建立：

1. 编译期任务数断言；
2. 完整运行时任务表注册测试；
3. CI/构建阶段对不同 `APP_ACTIVE_PROFILE` 的容量检查。

### 6.3 P2：修复后仍需验证调度裕量

调度器窗口预算为 800 µs（`App/app_scheduler.h:19`），`should_defer()` 会在任务预计超过窗口时延后 SERVICE 及更低关键度任务（`App/app_scheduler.c:62-75`）。新增 Motor 任务预算为 120 µs，OLED 的关键度为 SERVICE、预算为 60 µs。

容量修复后，OLED 应能启动，但仍应实机检查：

- `OLED_Service` 的 `deferred_count`；
- Motor、IMU 与 OLED 的实际 WCET；
- OLED 是否存在持续饥饿或刷新抖动；
- 1 ms 高负载周期是否经常超过 800 µs 窗口。

这属于后续性能验证，不是当前“完全不启动”的主根因。

### 6.4 P2：引脚权威文档漂移

`docs/G3519_LQFP64_PIN_AUDIT.md` 中部分“已释放”或旧分配描述与当前 SysConfig 不一致。当前配置已经使用：

- PA29/PA30：左编码器 QEI；
- PA26/PA27：右编码器捕获；
- PB12/PB13：TB6612 PWM；
- PB17/PB18/PB19/PB20/PB4：TB6612 控制。

该问题不是 OLED 失效的直接原因，但会降低后续接线审计和外设资源分配的可信度。

## 7. 修复建议

> 本报告仅提出建议，尚未实施任何修改。

### 7.1 必须修复：提高调度器容量并保留余量

将 `APP_SCHEDULER_MAX_TASKS` 从 16 提高到至少 17。为避免下一次新增任务立即触顶，建议配置为 **20**，同时评估 RAM 增量：

```c
#define APP_SCHEDULER_MAX_TASKS 20U
```

不建议只删除或禁用 `Strategy`、`VehicleStatus`、OLED 等任务来规避，因为这会掩盖容量设计缺陷并丢失功能。

### 7.2 必须修复：增加编译期断言

在 `k_runtime_tasks` 定义后加入任务数检查，使同类问题在编译阶段失败。实施前应以 TI Arm Clang 5.1.1.LTS 的当前 C 标准设置验证 `_Static_assert` 支持；若工程标准不允许，则使用工程兼容的静态断言宏。

建议同时定义统一计数宏，避免表达式重复：

```c
#define APP_RUNTIME_TASK_COUNT \
    (sizeof(k_runtime_tasks) / sizeof(k_runtime_tasks[0]))

_Static_assert(APP_RUNTIME_TASK_COUNT <= APP_SCHEDULER_MAX_TASKS,
               "Runtime task table exceeds scheduler capacity");
```

### 7.3 必须补测：完整任务表注册

增加一个集成测试，至少覆盖：

- DRIVE + TB6612 enabled；
- DRIVE_DUAL + TB6612 enabled；
- 所有任务均可注册；
- 最终 `task_count` 等于编译后的任务表长度；
- 超容量时错误在测试中明确暴露。

### 7.4 改善启动失败可观测性

在不依赖完整运行时调度的前提下，保留一个最小故障报告路径。可选方案包括：

- LED 闪烁编码“初始化阶段 + 错误码”；
- 在关闭中断前通过已初始化 UART 发出单条故障记录；
- 将初始化阶段和错误码写入可调试的全局故障快照；
- 调试构建中使用可观察的错误循环，而不是单次 `WFI`。

实现时必须满足现有分层、错误码和 ISR 规则，且不要让故障报告依赖 OLED 自身。

### 7.5 更新引脚权威文档

以 SysConfig 和已确认的原理图/接线为准，更新 `docs/G3519_LQFP64_PIN_AUDIT.md`，明确编码器和 TB6612 的当前占用，避免后续重复分配。

## 8. 建议的修复后验证清单

### 8.1 构建与静态验证

- [ ] 使用 CCS project MCP 的 `buildProject` 构建，不能直接运行 gmake
- [ ] 编译期任务数断言通过
- [ ] 构建日志无新增 warning/error
- [ ] 确认 DRIVE 和 DRIVE_DUAL 条件下任务数均不超过容量
- [ ] 确认 `Debug/ti_msp_dl_config.h` 中 OLED 仍为 I2C1/PB3/PB2/400 kHz

### 8.2 调试器验证

- [ ] `AppRuntime_Init()` 返回 `ERR_OK`
- [ ] `G_runtime_initialized == true`
- [ ] 调度器 `task_count == 17`
- [ ] `Strategy` 任务注册成功
- [ ] `Oled_Service()` 被周期调用
- [ ] OLED 状态依次经过 `POWERUP_WAIT → INIT_START → INIT_WAIT → READY`
- [ ] `G_oled_last_error == ERR_OK`

### 8.3 I2C/OLED 实机验证

- [ ] PB2/SCL 与 PB3/SDA 空闲时为高电平，确认外部上拉存在且电压正确
- [ ] 上电后能观察到 OLED 地址访问和 ACK
- [ ] 能观察到 SSD1306 初始化命令序列
- [ ] 屏幕进入 READY 后能完成整帧刷新
- [ ] 若仍不亮，检查模块地址、供电、复位方式、焊接和线序

### 8.4 整车回归

- [ ] TB6612 双通道方向控制正常
- [ ] PB12/PB13 PWM 输出正常
- [ ] STBY = PB4 行为正确
- [ ] 双编码器反馈正常
- [ ] IMU、循迹、按键、菜单、OLED 同时运行
- [ ] 读取所有任务的 `run_count`、`deferred_count`、`deadline_misses`、`wcet_us`
- [ ] Motor 使能和高负载时 OLED 不发生长期饥饿
- [ ] 故障安全停机不会破坏 OLED/I2C 引脚配置

## 9. 审计边界与剩余不确定性

本报告通过代码路径证明：**当前配置即使所有硬件初始化均成功，也会在调度器注册阶段必然失败**。因此 OLED 不亮已有确定的软件解释。

但由于本轮未连接实机，以下物理层问题尚未通过测量排除：

- OLED 模块供电、地线和连接器问题；
- I2C 上拉缺失或总线被外部器件拉低；
- OLED 实际地址或控制器型号与代码不符；
- TB6612 电机电源噪声、地弹或欠压复位；
- 烧录的 ELF 是否确为 2026-07-24 19:35:40 的当前构建产物。

这些问题不影响任务容量缺陷成立。应先修复 P0，再进行实机 I2C 与电源完整性验证；否则当前固件无法进入足以观察 OLED 行为的正常运行状态。

## 10. 最终判定

**最终判定：TB6612 适配新增 Motor 调度任务后，运行时任务总数由容量边界推至 17，而调度器仍限制为 16，造成 `AppRuntime_Init()` 必然返回 `ERR_RANGE`。主循环不启动，OLED 服务状态机无法发送 SSD1306 初始化序列，这是当前 OLED 完全不亮的首要且确定性根因。**


## 11. 修复执行状态

截至 2026-07-25，本报告中的 P0 根因已经完成软件修复：

- `APP_SCHEDULER_MAX_TASKS` 已由 16 调整为 20；
- 运行时任务表已增加编译期容量断言；
- 加入整车测试任务后，当前 DRIVE 配置预计为 18 个运行时任务，仍低于容量上限；
- OLED 已恢复进入周期服务链路，并增加上电模块状态总览；
- 已增加按键触发的电机、IMU、循迹与 UART 顺序测试；
- 已通过 CCS project MCP 完成 managed build，构建日志无 warning/error。

需要强调：软件构建成功只能证明原 17/16 调度容量故障已解除，并不能替代实机验证。OLED 点亮、I2C ACK、电机实际方向、姿态方向以及 VOFA+ 26 通道解析仍需在目标板上确认。
