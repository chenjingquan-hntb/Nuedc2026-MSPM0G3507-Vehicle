# Nuedc2026 — 嵌入式 C 编码规范 & 架构设计

> **版本**: 1.1 | **最后更新**: 2026-07-24 | **强制等级**: 所有条目均为 MUST（强制）

---

## 目录

1. [产出标准](#1-产出标准)
2. [架构分层](#2-架构分层)
3. [目录结构](#3-目录结构)
4. [依赖规则](#4-依赖规则)
5. [事件通信机制](#5-事件通信机制)
6. [接口规范](#6-接口规范)
7. [命名约定](#7-命名约定)
8. [函数规范](#8-函数规范)
9. [防御式编程](#9-防御式编程)
10. [错误码体系](#10-错误码体系)
11. [调试日志系统](#11-调试日志系统)
12. [ISR / 中断处理规范](#12-isr--中断处理规范)
13. [模块生命周期](#13-模块生命周期)
14. [测试桩标准](#14-测试桩标准)
15. [分支与回滚](#15-分支与回滚)
16. [禁止事项](#16-禁止事项)

---

## 1. 产出标准

| 标准 | 含义 |
|------|------|
| **可编译** | 提交前通过 CCS 编译，**零警告**（`-Wall -Wextra` 等效级别） |
| **可测试** | 每个模块必须附带最小化测试桩（见 [§14](#14-测试桩标准)） |
| **可替换** | 模块间零耦合，允许比赛现场 **30 分钟**内替换任意模块 |
| **可理解** | 代码即文档，注释说明 **"为什么"** 而非 "是什么" |

---

## 2. 架构分层

```
┌──────────────────────────────────────────────────────┐
│  App (应用层)                                         │
│  状态机 | 任务调度 | 赛时策略                          │
│  文件: app_fsm, app_scheduler, app_strategy          │
├──────────────────────────────────────────────────────┤
│  Module (功能模块层)                                   │
│  电机 | IMU | 编码器 | 舵机 | 通信 | 电源管理          │
│  仅调用 BSP 层接口，同层通过事件/消息通信              │
│  文件: motor, imu, encoder, servo, comm, power       │
├──────────────────────────────────────────────────────┤
│  BSP (板级支持包)                                     │
│  封装 HAL，提供统一硬件抽象                            │
│  文件: bsp_pwm, bsp_gpio, bsp_spi, bsp_uart,         │
│        bsp_adc, bsp_timer, bsp_encoder               │
├──────────────────────────────────────────────────────┤
│  HAL (DriverLib / CMSIS)                             │
│  TI 提供，不可修改                                    │
└──────────────────────────────────────────────────────┘
```

- BSP 层缺少的抽象接口 → 向用户申请后在对应模块补写
- 不允许 Module 直接调用 TI DriverLib API (`DL_GPIO_*`, `DL_SPI_*` 等)，必须通过 BSP 封装

---

## 3. 目录结构（三级文件为示例）

```
3519_Base/
├── App/                    # 应用层
│   ├── app_fsm.c/h         # 状态机
│   ├── app_scheduler.c/h   # 任务调度
│   └── app_strategy.c/h    # 赛时策略
├── Module/                 # 功能模块层
│   ├── motor.c/h           # 电机驱动
│   ├── imu.c/h             # IMU (BMI088)
│   ├── encoder.c/h         # 编码器
│   ├── servo.c/h           # 舵机
│   ├── comm.c/h            # 通信
│   └── power.c/h           # 电源管理
├── BSP/                    # 板级支持包
│   ├── bsp_pwm.c/h
│   ├── bsp_gpio.c/h
│   ├── bsp_spi.c/h
│   ├── bsp_uart.c/h
│   ├── bsp_adc.c/h
│   ├── bsp_timer.c/h
│   └── bsp_encoder.c/h
├── Config/                 # 全局配置 & 常量
│   ├── config_board.h      # 板级硬件定义 (引脚映射、通道号)
│   ├── config_params.h     # 可调参数 (PID、阈值、速度限幅)
│   └── config_errors.h     # 错误码定义
├── System/                 # 系统工具
│   ├── sys_event.c/h       # 事件/消息队列
│   ├── sys_debug.c/h       # 调试日志
│   └── sys_assert.c/h      # 断言 & 故障处理
├── Test/                   # 测试桩
│   ├── test_motor.c
│   ├── test_imu.c
│   └── test_common.c/h     # 测试公共函数
├── docs/                   # 规范 & 文档
│   └── CODING_STANDARD.md
├── main.c                  # 入口 (启动 → 初始化 → 调度循环)
├── isr.c/h                 # ISR 集中管理
└── empty.syscfg            # SysConfig 外设配置
```

> **SysConfig 生成的文件** (`ti_msp_dl_config.c/h`) 仍生成到 `Debug/` 目录，不提交到 Git。由 `main.c` 调用 `SYSCFG_DL_init()` 初始化基础外设。

---

## 4. 依赖规则

```
允许:    App → Module → BSP → HAL     (自上而下)
允许:    Module ↔ Module               (仅通过事件/消息，见 §5)
允许:    BSP ↔ BSP                     (仅通过事件/消息)
禁止:    BSP → Module → App           (反向依赖)
禁止:    A → B → A                     (循环依赖)
禁止:    Module → TI DriverLib 直接调用 (必须经过 BSP)
```

- **头文件 include 方向**必须与调用依赖方向完全一致
- 编译前执行 `grep -r "#include.*bsp_" Module/` 确认 Module 层只 include 了 BSP 头文件
- 同层模块之间**禁止 `#include` 对方头文件**

---

## 5. 事件通信机制

同层模块（Module ↔ Module, BSP ↔ BSP）**禁止直接函数调用**，统一通过事件队列解耦：

### 事件结构体

```c
typedef enum {
    EVENT_MOTOR_STALL,          // 电机堵转
    EVENT_IMU_DATA_READY,       // IMU 数据就绪
    EVENT_ENCODER_OVERFLOW,     // 编码器溢出
    EVENT_BATTERY_LOW,          // 电池低电压
    EVENT_EMERGENCY_STOP,       // 紧急停车
    EVENT_TIMER_1MS,            // 1ms 系统节拍
    EVENT_TIMER_10MS,           // 10ms 控制节拍
    // ... 按需扩展
} Event_ID_t;

typedef struct {
    Event_ID_t  id;             // 事件类型
    uint32_t    timestamp_ms;   // 时间戳 (系统上电后)
    void       *data;           // 附加数据 (可为 NULL)
    uint8_t     data_len;       // 数据长度
} Event_t;
```

### 发布/订阅

```c
// 发布事件 (ISR 或模块中调用)
void Event_Publish(Event_ID_t id, void *data, uint8_t len);

// 订阅事件 (初始化时注册回调)
void Event_Subscribe(Event_ID_t id, void (*callback)(Event_t *e));
```

### 使用约束

- 事件处理函数必须在 **50μs 以内**完成（不允许在回调中做浮点运算、printf 等）
- 耗时处理通过**设置标志位 + 主循环轮询**完成
- `Event_Publish()` 本身必须在 **10μs 内**返回

---

## 6. 接口规范

### 头文件模板

```c
/**
 * @file    motor.h
 * @brief   电机控制模块 — 带 PID 的速度闭环控制
 * @version 1.0
 * @date    2026-07-06
 *
 * @依赖层:   BSP (bsp_pwm, bsp_encoder, bsp_gpio)
 * @被依赖层: App (app_fsm, app_strategy), Module (chassis)
 * @硬件资源: TIMG0 CH0-1 (PWM), TIMG1 (编码器捕获), GPIO A8/A9/A10/A11 (方向)
 *
 * @note      所有速度单位：encoder ticks / 10ms
 * @note      电机方向定义：正数为前进，负数为后退
 * @warning   调用任何函数前必须先调用 Motor_Init()
 */
```

### 文件命名

- C 文件: `<层>_<模块名>.c`
- 头文件: `<层>_<模块名>.h`
- BSP: `bsp_pwm.c`, `bsp_pwm.h`
- Module: `motor.c`, `motor.h`
- App: `app_fsm.c`, `app_fsm.h`

### 头文件防护

```c
#ifndef BSP_PWM_H
#define BSP_PWM_H
// ...
#endif // BSP_PWM_H
```

---

## 7. 命名约定

| 类型 | 格式 | 示例 | 规则 |
|------|------|------|------|
| 全局函数 | `模块名_动作_宾语` | `Motor_SetSpeed()` | 模块名前缀，PascalCase |
| 局部函数 (static) | `动作_宾语` | `update_pid()` | snake_case，仅在本 .c 可见 |
| 全局变量 | `G_模块名_描述` | `G_motor_target_speed` | 头文件中禁止暴露，用 `extern` 仅在必要时 |
| 局部变量 | `描述_修饰` | `current_speed`, `error_sum` | snake_case |
| 宏定义 | `模块名_描述` | `MOTOR_MAX_SPEED` | 全大写，下划线分隔 |
| 枚举类型 | `模块名_分类_t` | `Motor_State_t` | typedef，后缀 `_t` |
| 枚举值 | `模块名_值名` | `MOTOR_STATE_IDLE` | 全大写，与枚举类型对应 |
| 结构体类型 | `模块名_分类_t` | `Motor_Data_t` | typedef，后缀 `_t` |
| 局部常量 | `k_描述` | `k_pid_kp`, `k_max_retry` | snake_case，`k_` 前缀 |

### 注释书写规范

- **函数注释**：使用 `/** @brief ... @param ... @retval ... @note ... @warning ... */` 格式
- **行内注释**：`// 为什么这样做`，不使用 `/* */`
- **禁止**注释 "是什么"（代码已说明），只注释 **"为什么"**（设计意图、边界条件、硬件限制、已知问题）
- 示例：
  ```c
  // 使用 80% 而非 100% 占空比上限：全开时功率 MOSFET 发热量增大 3 倍，
  // 实测 85% 以上在室温 35°C 环境下 2 分钟触发过热保护 → 限幅到 80%
  #define MOTOR_DUTY_MAX  80
  ```

---

## 8. 函数规范

### 签名规则

- 返回 `int` 错误码（见 [§10](#10-错误码体系)），不返回 `void`（除 ISR、回调、初始化）
- 每个函数 **只做一件事**，参数不超过 **5 个**
- 超过 5 个参数 → 重构为结构体传参

### 示例

```c
/**
 * @brief   设置指定电机的目标速度
 * @param   id:    电机标识 (MOTOR_L 或 MOTOR_R)
 * @param   speed: 目标速度，范围 [-MOTOR_MAX_SPEED, MOTOR_MAX_SPEED]
 * @retval  ERR_OK:      成功
 * @retval  ERR_PARAM:   参数错误
 * @retval  ERR_NOT_INIT: 模块未初始化
 * @retval  ERR_FAULT:   硬件故障
 * @note    仅更新目标值，实际 PWM 输出由 PID 定时中断更新
 * @warning  速度单位统一为 encoder ticks / 10ms，禁止混用 RPM 或百分比
 */
int Motor_SetSpeed(Motor_ID_t id, int16_t speed);
```

### 长度限制

- 单函数 **≤ 60 行**（不含注释和空行）
- 单文件 **≤ 500 行**
- 超限 → 拆分子函数或子模块

---

## 9. 防御式编程

### 强制入口检查（每个函数，无一例外）

```c
int Motor_SetSpeed(Motor_ID_t id, int16_t speed) {
    // 1. 参数校验：枚举值合法
    if (id != MOTOR_L && id != MOTOR_R) {
        Debug_Log(LOG_ERROR, "Motor", "Invalid motor ID: %d", id);
        return ERR_PARAM;
    }

    // 2. 范围校验：值在合理范围内（超出则限幅 + 告警，不静默裁剪）
    if (speed < -MOTOR_MAX_SPEED || speed > MOTOR_MAX_SPEED) {
        Debug_Log(LOG_WARN, "Motor", "Speed %d clamped to range", speed);
        speed = (speed > 0) ? MOTOR_MAX_SPEED : -MOTOR_MAX_SPEED;
    }

    // 3. 状态校验：模块必须已初始化且无故障
    if (!g_motor_initialized) {
        Debug_Log(LOG_ERROR, "Motor", "Motor not initialized");
        return ERR_NOT_INIT;
    }

    // 4. 业务逻辑
    g_motor_target[id] = speed;
    return ERR_OK;
}
```

### 检查顺序（固定不变）

```
参数校验 → 范围校验 → 状态校验 → 业务逻辑
```

- **参数非法** → 返回 `ERR_PARAM`，不静默修正
- **范围越界** → 限幅 + 日志告警（WARN），继续执行
- **状态非法** → 返回错误码（ERROR），不执行

---

## 10. 错误码体系

统一在 `Config/config_errors.h` 中定义：

```c
// 通用 (0 ~ -9)
#define ERR_OK             0     // 成功
#define ERR_PARAM         -1     // 参数非法
#define ERR_RANGE         -2     // 数值越界
#define ERR_NOT_INIT      -3     // 模块未初始化
#define ERR_TIMEOUT       -4     // 超时
#define ERR_BUSY          -5     // 资源忙

// 硬件 (-10 ~ -19)
#define ERR_FAULT         -10    // 硬件故障
#define ERR_NACK          -11    // 外设无应答 (I2C/SPI)
#define ERR_CRC           -12    // 校验错误

// 通信 (-20 ~ -29)
#define ERR_COMM_LOST     -20    // 通信中断
#define ERR_COMM_PARSE    -21    // 协议解析失败

// 应用 (-30 ~ -39)
#define ERR_STRATEGY      -30    // 策略拒绝执行
#define ERR_TIMING        -31    // 时序冲突
```

- 所有函数返回 `int`，**返回值必须被检查**
- 调用方模板：
  ```c
  int ret = Motor_SetSpeed(MOTOR_L, target);
  if (ret != ERR_OK) { return ret; }  // 向上传播
  ```

---

## 11. 调试日志系统

```c
typedef enum {
    LOG_DEBUG,    // 详细调试信息 (仅本地开发)
    LOG_INFO,     // 状态变更
    LOG_WARN,     // 可恢复异常
    LOG_ERROR,    // 不可恢复错误
    LOG_FATAL     // 系统级故障 → 进入安全模式
} Log_Level_t;

void Debug_Log(Log_Level_t level, const char *tag, const char *fmt, ...);
```

### 日志规则

| 级别 | 何时使用 | 发布时保留 |
|------|---------|-----------|
| DEBUG | 变量值、函数进出 | **删除** |
| INFO | 状态机跳转、任务切换 | 保留 |
| WARN | 参数超限、重试成功 | 保留 |
| ERROR | 模块故障、通信失败 | 保留 |
| FATAL | 系统崩溃前 | 保留 |

- 禁止在 ISR 中调用 `Debug_Log()`
- `LOG_FATAL` 后调用 `Sys_SafeMode()` 进入安全状态（全部电机停转，LED 告警闪烁）

---

## 12. ISR / 中断处理规范

### 强制规则

- ISR 内 **禁止**：浮点运算、`printf`/`Debug_Log`、任何阻塞调用、动态内存分配
- ISR 执行时间 **≤ 5μs**（目标：Cortex-M0+ @ 80MHz ≈ 400 指令周期）
- ISR 内只做三件事：读取硬件寄存器 → 更新标志位/缓冲区 → 发布快速事件

### 模板

```c
void TIMG1_IRQHandler(void) {
    // 1. 读取硬件
    uint32_t status = DL_Timer_getPendingInterrupt(TIMG1);
    DL_Timer_clearInterruptStatus(TIMG1, status);

    // 2. 更新缓冲区
    g_encoder_ticks[MOTOR_L]++;

    // 3. 发布事件（Event_Publish 保证 10μs 内返回）
    Event_Publish(EVENT_ENCODER_TICK, NULL, 0);
}
```

### ISR 文件管理

- 所有 ISR 集中定义在 `isr.c` 中（便于审查中断延迟）
- 外设回调函数 (callback) 放在对应 BSP 文件中

---

## 13. 模块生命周期

每个 BSP/Module 层模块必须实现三个标准接口：

```c
int  Motor_Init(void);       // 初始化硬件 & 状态 → 返回 ERR_OK/ERR_FAULT
int  Motor_DeInit(void);     // 反初始化 → 释放资源，回到安全状态
int  Motor_SelfTest(void);   // 自检 → 验证硬件连接 & 通信正常
```

### 调用时机

```
main()
  ├── BSP 层 Init × N (按依赖顺序: GPIO → Timer → PWM → SPI → ...)
  ├── Module 层 Init × N
  ├── Module 层 SelfTest × N  (全部通过后才进入 App 初始化)
  ├── App_Init()
  ├── Event_Publish(EVENT_SYSTEM_READY)
  └── while(1) { App_Scheduler_Run(); }
```

### 故障处理

若 `SelfTest()` 失败：
- 若为**非关键模块** (如辅助传感器) → 标记为降级模式，继续运行
- 若为**关键模块** (如电机、电源) → 进入安全模式 (LED SOS 闪烁)，禁止启动

---

## 14. 测试桩标准

每个 Module 层模块必须附带测试桩，存放在 `Test/` 目录：

```c
// Test/test_motor.c
#include "motor.h"
#include "test_common.h"

int Test_Motor_Init(void) {
    ASSERT_EQ(Motor_Init(), ERR_OK);
    ASSERT_EQ(Motor_SelfTest(), ERR_OK);
    return TEST_PASS;
}

int Test_Motor_SetSpeed_Normal(void) {
    Motor_Init();
    ASSERT_EQ(Motor_SetSpeed(MOTOR_L, 100), ERR_OK);
    ASSERT_EQ(Motor_SetSpeed(MOTOR_L, -100), ERR_OK);
    return TEST_PASS;
}

int Test_Motor_SetSpeed_Invalid_ID(void) {
    Motor_Init();
    ASSERT_EQ(Motor_SetSpeed(99, 100), ERR_PARAM);
    return TEST_PASS;
}

int Test_Motor_SetSpeed_NotInit(void) {
    ASSERT_EQ(Motor_SetSpeed(MOTOR_L, 100), ERR_NOT_INIT);
    return TEST_PASS;
}

// 测试注册表
Test_Case_t g_motor_tests[] = {
    {"Motor_Init",         Test_Motor_Init},
    {"SetSpeed_Normal",    Test_Motor_SetSpeed_Normal},
    {"SetSpeed_InvalidID", Test_Motor_SetSpeed_Invalid_ID},
    {"SetSpeed_NotInit",   Test_Motor_SetSpeed_NotInit},
};
```

### 测试要求

- 每个模块至少覆盖：初始化、正常路径、边界值、非法参数、未初始化调用
- 测试函数命名：`Test_<模块>_<功能>_<场景>`
- 测试桩标注为 `#ifdef INCLUDE_TESTS` 条件编译，正式编译时排除

---

## 15. 分支与回滚

### 分支命名

| 类型 | 格式 | 示例 |
|------|------|------|
| 功能开发 | `feat/<scope>-<描述>` | `feat/bsp-spi-init`, `feat/module-motor-pid`, `feat/system-tick` |
| 修复 | `fix/<scope>-<描述>` | `fix/module-imu-drift` |
| 文档 | `docs/<描述>` | `docs/coding-standard` |

### 分支与合并策略

```
main ─────────────────────────────○ (稳定版本，仅由用户合并)
  └── dev ──────○────○────○──────○ (日常开发，Agent 默认工作分支)
       ├── feat/bsp-spi ──→ ──┘
       ├── feat/module-motor ─→ ─┘
       └── fix/xxx ───────────→ ─┘
```

### 快速回滚

- 集成失败时，**15 分钟内**决定：修复 or 回滚
- 回滚命令：
  ```bash
  git checkout dev
  git branch -D feat/xxx
  ```
- 禁止对 `dev` 和 `main` 分支执行 `git reset --hard` 和 `--force push`

---

## 16. 禁止事项

1. **禁止** 在 `.h` 文件中暴露全局变量 (`extern G_xxx`)
2. **禁止** 使用 `delay_ms()` / `for` 死等循环 (用定时器回调替代)
3. **禁止** 在 ISR 中调用阻塞函数、浮点运算、`printf`
4. **禁止** 直接调用 TI DriverLib API (`DL_xxx`) — 必须经过 BSP 封装
5. **禁止** 跨层 include (`Module/` 中 `#include "App/..."`)
6. **禁止** 同层直接函数调用 (Module → Module)，必须通过事件
7. **禁止** 使用 `goto`、递归函数、可变长数组 (VLA)
8. **禁止** `printf`/`sprintf` 系列，统一使用 `Debug_Log()`
9. **禁止** 向 `dev` 或 `main` 执行 `--force push`
10. **禁止** 提交含有 `// TODO` 或 `// FIXME` 的代码
11. **禁止** 硬编码引脚号/通道号 → 必须在 `config_board.h` 中定义
12. **禁止** 忽略函数返回值 (必须显式 `(void)` 或检查)

---

> **本规范强制执行。所有不合规的代码将被拒绝合并到 `dev` 分支。**
