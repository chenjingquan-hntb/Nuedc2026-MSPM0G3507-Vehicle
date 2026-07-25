# 二维视觉云台控制算法落地执行计划

## 1. 文档目标

本文基于现有安全运行框架，面向 MSPM0G3519 PM/LQFP-64 主控板、BMI088、MaixCAM 和双 QD4310 电机，给出落地可调试云台闭环的分阶段执行方案。本文是后续路线，不代表所列闭环功能已经默认启用。

本方案解决的核心问题是：

- 控制不依赖云台上电时的绝对水平或绝对航向；
- 长期目标参考由视觉提供，BMI088 只负责高频角速度和短时相对旋转；
- 用 BMI088 把几十毫秒前采集的视觉误差传播到当前时刻，降低视觉处理延迟造成的启动迟滞；
- 运动期间禁止把真实低速角速度学习成 gyro bias；
- 在 MSPM0G3519 soft-float、1 ms 合作式调度和 800 us 窗口约束下保持确定性；
- 任一视觉、IMU、CAN 或电机反馈异常都能进入可预测的安全状态。

本文是编码执行依据，不代表相关功能已经实现或通过实机验收。

## 2. 完成定义

只有同时满足以下条件，才可以认为云台控制算法完成：

1. BMI088 样本具有可用于积分和历史查询的时间语义，不再固定假定每帧都是 2 ms。
2. 姿态模块能查询指定历史时刻到当前时刻的 gyro-only 相对旋转。
3. 视觉 `source_age_ms` 和 `received_ms` 被完整传递到控制层。
4. 视觉像素误差可以按相机内参和 IMU 到相机安装旋转补偿到当前时刻。
5. 云台控制不使用绝对欧拉角作为主要误差输入。
6. `motion_expected` 在启动、跟踪、制动、换向和短时目标丢失期间保持正确状态。
7. 状态机能够实际进入 `MOTOR_ARMED`、`TRACKING` 和 `TARGET_LOST_HOLD`。
8. 角速度内环具有输出限幅、积分限幅、抗饱和、目标丢失清积分和安全停机。
9. 调度器实测 WCET 和窗口余量满足本文件验收门槛。
10. 主机回归、CCS Debug 构建、低能量台架和视觉延迟测试全部通过。

## 3. 实施边界

### 3.1 控制对象

- 视觉目标在测试阶段视为固定靶面。
- BMI088 与相机刚性安装在云台运动部分。
- BMI088 只能观测旋转，不能补偿底盘平移或目标自身运动造成的视差。
- 第一帧目标位置仍必须由视觉给出；IMU 不负责在无视觉观测时寻找目标。

### 3.2 分层约束

继续保持：

```text
App -> Module -> BSP -> DriverLib
App -> System
Module 同层通信 -> 事件、快照或同一模块内部单元
```

- 不新增 BSP 公共接口。本计划所需时间、IMU、姿态、视觉和控制改动均可在 System、Module、App 和 Config 层完成。
- 不直接编辑 `empty.syscfg`；本计划首版预计不需要修改 SysConfig。
- 不让控制器直接调用 DriverLib。
- 不使用动态内存、阻塞等待、busy-wait、递归、VLA 或 `printf`。
- 所有新增函数返回 `int`，参数不超过 5 个，函数不超过 60 行，文件不超过 500 行。

### 3.3 控制职责边界

```text
视觉：长期目标方向与位置误差
BMI088 gyro：短时相对旋转、高频角速度反馈
BMI088 accel：低频 roll/pitch 维护和状态诊断
QD4310 feedback：电机使能、速度、角度、电流、故障和静止确认
App 状态机：是否允许运动、目标丢失策略、安全降级
```

绝对欧拉角只能用于显示、诊断、软限位辅助或低频水平参考，禁止直接作为视觉跟踪主误差。

## 4. 当前工程基线

### 4.1 已具备能力

- 双轴运动 Profile 已提供为 `APP_PROFILE_DRIVE_DUAL`，但当前默认仍是 `APP_PROFILE_DRIVE`；进入 CAN/云台联调前必须显式切换并重新构建。
- 姿态模块完成 5 s 上电 gyro bias 校准、四元数积分、重力校正、在线 bias 和温漂模型。
- `Attitude_GetAngularRate()` 已输出 `scale * (gyro - effective_bias)`，且不应用零角速率置零。
- `Attitude_SetMotionExpected()` 已能在运动期间冻结 bias 和温漂学习。
- MaixCAM 协议已传输 X/Y 像素误差、序号、置信度、`source_age_ms` 和接收时间。
- QD4310 已支持使能、失能、电流命令、低速命令和双轴反馈。
- CAN、视觉、IMU、电机、调度器和健康监控已有安全框架。

### 4.2 当前行为

当前状态机只实际到达：

```text
BOOT -> SELF_TEST -> IMU_CALIBRATING -> MOTION_SELF_TEST -> STANDBY
                                                           -> SAFE_STOP / FAULT
```

`MOTION_SELF_TEST` 只执行一次受限的双轴相对原位动作检查；完成后运行时恢复周期发送双电机 Disable。因此当前固件仍是安全 bring-up 基线，不是视觉跟踪闭环版本。

## 5. 缺陷与优先级

| ID | 优先级 | 缺陷 | 直接后果 | 处理阶段 |
|---|---|---|---|---|
| GIM-P0-01 | P0 | IMU 样本没有采样时间，只使用固定 2 ms | 调度抖动或丢样时相对角度错误 | Phase 1 |
| GIM-P0-02 | P0 | 没有 gyro-only 相对旋转历史 | 无法把旧视觉误差传播到当前 | Phase 2 |
| GIM-P0-03 | P0 | App 快照丢弃视觉源年龄和接收时间 | 无法确定视觉曝光时刻 | Phase 3 |
| GIM-P0-04 | P0 | IMU、相机和电机轴映射未冻结 | 可能形成正反馈或轴耦合错误 | Phase 3 |
| GIM-P0-05 | P0 | `motion_expected` 没有由运行状态维护 | 低速运动可能被静止约束吞掉 | Phase 4 |
| GIM-P0-06 | P0 | 状态机没有使能、跟踪和丢失保持路径 | 电机无法进入闭环 | Phase 4 |
| GIM-P1-01 | P1 | 没有视觉位置外环和角速度内环 | 无法生成目标速率和电流 | Phase 5 |
| GIM-P1-02 | P1 | 没有积分抗饱和和目标丢失清理 | 易出现恢复冲击和积分失控 | Phase 5 |
| GIM-P1-03 | P1 | 当前硬实时声明预算为 790/800 us | 新增控制任务可能立即超窗 | Phase 0/6 |
| GIM-P1-04 | P1 | 只有 Z 轴 gyro scale 经实测验证 | pitch 轴相对角度精度未知 | Phase 8 |
| GIM-P1-05 | P1 | 没有机械限位与编码器连续角管理 | 接近限位时可能继续积分 | Phase 7/8 |
| GIM-P1-06 | P1 | 上电校准缺少 App 明确静止许可 | App 已知运动时仍可能把运动写成启动 bias | Phase 1/4 |
| GIM-P2-01 | P2 | gyro 为 +/-2000 dps、532 Hz BW | 微动噪声和量化不理想 | Phase 8 |
| GIM-P2-02 | P2 | 温漂先验禁用 | 长时间运动温变时 bias 依赖启动值 | Phase 8 |

P0 未完成前禁止使能电机闭环。P1 未完成前只能执行限流台架测试。P2 允许在闭环基本稳定后通过实机数据迭代。

## 6. 目标控制架构

```text
MaixCAM exposure at t_capture
        |
        | image processing + UART delay
        v
VisionComm target(error_px, source_age_ms, received_ms)
        |
        v
AppGimbal Inertial Target Propagator
        |  query BMI088 gyro-only rotation: t_capture -> now
        |  rotate target ray into current camera frame
        v
current angular error (yaw/pitch)
        |
        v
Vision position outer loop (P first, optional limited D later)
        |
        v
target yaw/pitch rate
        |
        v
BMI088 rate inner loop (PI + anti-windup)
        |
        v
bounded yaw/pitch current command
        |
        v
QD4310 current mode -> gimbal
```

多速率建议：

```text
BMI088 sample / rate estimate       500 Hz
gyro-only history update            500 Hz
inertial target propagation         500 Hz
outer target-rate update            500 Hz using propagated target
QD4310 current command              200 Hz / 5 ms
new visual correction               on each new valid vision sequence
temperature refresh                   1 Hz
OLED / telemetry                    diagnostic rate only
```

## 7. 时间语义设计

### 7.1 设计原则

视觉协议的 `source_age_ms` 只有毫秒分辨率，因此首版不必建立跨系统同步时钟，但必须区分：

- IMU 实际相邻样本周期；
- 视觉帧在 MCU 接收时的年龄；
- IMU 历史中最接近视觉曝光时刻的样本。

### 7.2 IMU 样本扩展

先在 `System/sys_time.h` 增加一致性时间快照：

```c
typedef struct {
    uint32_t time_ms;
    uint16_t counter_us;
} SysTime_Stamp_t;

int SysTime_GetStamp(SysTime_Stamp_t *stamp);
```

实现采用“读取 ms、读取 counter、再次读取 ms”的有界一致性检查；若前后 ms 不同，最多重试一次，仍不一致则返回 `ERR_BUSY`，禁止无界循环。

随后修改 `Module/imu.h`：

```c
typedef struct {
    Imu_Vec3_t accel_mg;
    Imu_Vec3_t gyro_dps;
    float temperature_c;
    uint32_t sequence;
    uint32_t timestamp_ms;
    uint16_t timestamp_counter_us;
    bool temperature_valid;
} Imu_Sample_t;
```

时间戳在 gyro SPI 事务完成、数据转换成功、sequence 增加之前采集：

1. 调用 `SysTime_GetStamp()` 同时取得历史查询时间和相邻样本高分辨率计数。
2. 时间快照失败时，本帧不得提交为新样本。
3. 时间字段、六轴数据和 sequence 必须作为同一份快照一次性提交。

不新增 BSP 接口，不修改 SysConfig。

### 7.3 实际 dt

App 保存上一有效样本的 `timestamp_counter_us`，通过 16-bit 无符号差计算相邻周期：

```text
delta_us = current_counter - previous_counter
dt_s = delta_us * 1e-6
```

约束：

- 首帧只建立时间基准，不执行积分。
- `delta_us` 小于 500 us 或大于 10000 us 时返回 `ERR_TIMING`，清空相对旋转历史并请求安全停机。
- sequence 不连续时记录 dropped sample；首版不猜测缺失角增量。
- 姿态模块仍保留 `ATTITUDE_DT_MIN_S` 和 `ATTITUDE_DT_MAX_S` 最终范围检查。

### 7.4 视觉曝光时间

控制层使用：

```text
capture_ms = received_ms - source_age_ms
```

要求 MaixCAM 明确定义 `source_age_ms` 为曝光完成到报文生成的总年龄。如果其含义不同，必须先修订协议，禁止在 MCU 侧猜测。

### 7.5 上电校准门控

“上电不要求水平”不等于“允许上电运动”。5 s bias 校准必须同时满足：

- 双电机保持失能并有新鲜反馈确认；
- IMU sequence 连续、实际 dt 合法；
- 加速度模长稳定；
- gyro 未超过传感器异常上限；
- App 明确给出 `motion_expected=false`，且该许可只在已确认机械静止的启动阶段开放。

当前 `ATTITUDE_CALIBRATION_GYRO_MAX_DPS=30 dps` 只作为异常上限，不能证明静止。仅靠六轴 BMI088，恒定低速 yaw 与恒定 gyro bias 在物理上不可观测，因此不能用窗口方差作出“必然识别”的承诺。实现必须以 App 的明确静止许可作为主门控；门控为运动、加速度不可信或 gyro 超限时清空窗口并重新累计完整 5 s。若设备允许在运动平台上上电，必须增加编码器、外部姿态源或人工静止确认，不能把该场景伪装成纯 IMU 已解决。

## 8. gyro-only 相对旋转历史

### 8.1 文件组织

新增姿态模块内部单元：

```text
Module/attitude_history.c
Module/attitude_history.h
```

该单元属于 `attitude` 模块内部实现，不作为独立 peer module，不直接访问 IMU、BSP 或 App。

### 8.2 历史记录

建议容量：

```c
#define ATTITUDE_HISTORY_CAPACITY 96U
#define ATTITUDE_HISTORY_WINDOW_MS 120U
```

记录结构：

```c
typedef struct {
    uint32_t timestamp_ms;
    Attitude_Quaternion_t cumulative_rotation;
} AttitudeHistory_Entry_t;
```

96 个记录约占 `96 * 20 = 1920 bytes`。按 1.5 ms 最短正常调度间隔仍可覆盖约 144 ms，为 100 ms 视觉控制年龄保留余量。最终容量必须通过 map 文件确认，不允许超过可接受 SRAM 预算。

### 8.3 更新输入

历史必须使用：

```text
omega = gyro_scale * (gyro_raw - effective_bias)
```

禁止使用：

- 被 stationary 置零后的角速度；
- 带重力反馈的 Mahony 修正角速度；
- 绝对欧拉角差；
- 视觉误差反向修正 IMU 历史。

每个有效 IMU 样本使用相邻两帧修正角速度的梯形均值 `0.5 * (omega_prev + omega_now) * actual_dt` 积分到累计 gyro-only 四元数，然后写入环形历史。启动校准完成时以前一角速度为零建立历史基线；时间或 sequence 断裂后重新建立基线，禁止跨断点查询。

### 8.4 公共查询接口

在 `Module/attitude.h` 增加：

```c
int Attitude_GetRelativeRotation(uint32_t from_timestamp_ms,
                                 uint32_t to_timestamp_ms,
                                 Attitude_Quaternion_t *rotation);
```

接口语义必须固定为：

> 返回把 `from_timestamp_ms` 时刻 BMI088 body 坐标中的方向向量，变换到 `to_timestamp_ms` 时刻 BMI088 body 坐标所需的相对旋转。

该接口不隐式应用相机安装旋转。App 目标传播单元必须使用 `config_gimbal.h` 中的 body-to-camera 固定旋转完成坐标转换，禁止让 Module 层依赖相机配置。

返回规则：

- 空指针：`ERR_PARAM`。
- `to` 早于 `from` 或年龄超过历史窗口：`ERR_RANGE`。
- 历史尚未覆盖请求时刻：`ERR_BUSY`。
- 历史被时间异常或样本跳号清空：`ERR_TIMING`。
- 成功：`ERR_OK`。

时间比较全部使用无符号差值，必须包含 `uint32_t` 毫秒回绕测试。

### 8.5 插值

- 首版查询找到 `from` 和 `to` 两端最近的历史记录。
- 若目标时刻位于两个样本之间，使用带同半球处理的 normalized linear interpolation。
- 插值后强制单位化，单位四元数误差超过门槛时返回 `ERR_FAULT`。
- 禁止直接对欧拉角线性插值。

## 9. 视觉数据链路修复

### 9.1 快照字段

扩展 `AppGimbal_Snapshot_t`：

```c
uint16_t vision_source_age_ms;
uint32_t vision_received_ms;
uint32_t imu_timestamp_ms;
```

原 `timestamp_ms` 语义不明确，应删除或明确改名，禁止一个字段同时表示 IMU 和视觉时间。

### 9.2 拷贝要求

`AppGimbalVision_Service()` 必须从 `VisionComm_Target_t` 拷贝：

- `error_x_px`
- `error_y_px`
- `sequence`
- `source_age_ms`
- `received_ms`
- `confidence`
- `valid`

只有新 sequence 才触发一次视觉观测校正；重复读取同一快照不得重复校正预测目标。

### 9.3 数据有效性

控制器额外检查：

- `target.valid == true`
- `confidence >= VISION_CONTROL_CONFIDENCE_MIN`
- `source_age_ms <= VISION_CONTROL_SOURCE_AGE_MAX_MS`
- `now_ms - received_ms <= VISION_FRAME_STALE_TIMEOUT_MS`
- `capture_ms` 落在 IMU 历史覆盖范围

若视觉帧有效但 IMU 历史不足，不允许使用未补偿旧误差直接产生大电流。首版应限速降级，并记录 `delay_compensation_miss_count`。

## 10. 坐标系与相机模型

### 10.1 必须冻结的坐标系

编码前必须画出并实测确认：

```text
Image:  +X right, +Y down
Camera: +X right, +Y down/up, +Z forward（需冻结）
BMI088: sensor X/Y/Z
Gimbal: yaw positive direction, pitch positive direction
Motor:  QD4310 current/speed positive direction
```

禁止依赖“通常 yaw 是 Z、pitch 是 Y”的默认假设。

### 10.2 安装旋转

在 Config 层新增 `config_gimbal.h`，保存经过实测确认的固定参数：

- BMI088 body 到 camera 的固定安装四元数；
- camera yaw/pitch 到电机轴的符号；
- 相机 `focal_length_x_px`、`focal_length_y_px`；
- 图像误差是否已经以光心为零；
- 电机减速比、编码器方向和机械范围。

配置值未确认时使用显式 `GIMBAL_CALIBRATION_VALID=0U`，编译可以通过，但运行时不得进入 `MOTOR_ARMED`。

若 `R_bc` 表示 BMI088 body 到 camera 的固定旋转，`R_rel_body` 表示历史接口返回的 body 相对旋转，则 camera 坐标中的相对旋转为：

```text
R_rel_camera = R_bc * R_rel_body * transpose(R_bc)
```

该公式的正负方向和乘法顺序必须由“正 yaw、正 pitch、组合旋转”黄金向量测试锁定，不允许只凭公式未测试即上机。

### 10.3 像素到视线

视觉帧对应的归一化目标射线：

```text
ray_capture = normalize([
    error_x_px / focal_length_x_px,
    error_y_px / focal_length_y_px,
    1
])
```

随后用曝光时刻到当前时刻的相对旋转把射线变换到当前 camera 坐标，再计算：

```text
yaw_error   = atan2(ray_now.x, ray_now.z)
pitch_error = atan2(ray_now.y, ray_now.z)
```

这样避免直接用像素差做控制，也避免两轴同时运动时简单相减角度产生耦合错误。

### 10.4 物理边界

该传播只在以下假设下成立：

- 靶面相对世界固定；
- 相机到靶面的平移在一个视觉延迟窗口内可以忽略；
- BMI088 与相机刚性连接；
- 安装旋转正确；
- 视觉 `source_age_ms` 可信。

不满足时，必须依赖下一帧视觉重新校正，不得无限延长纯 IMU 预测。

## 11. 惯性目标传播单元

### 11.1 文件

新增：

```text
App/app_gimbal_target.h
App/app_gimbal_target.c
```

职责：

- 接收新的视觉目标；
- 查询曝光到当前的相对旋转；
- 维护当前预测目标射线；
- 在相邻视觉帧间用每个 IMU 增量继续传播；
- 输出当前 yaw/pitch 角度误差和质量状态；
- 不直接控制电机。

### 11.2 状态草案

```c
typedef struct {
    float yaw_error_deg;
    float pitch_error_deg;
    uint32_t source_sequence;
    uint32_t corrected_timestamp_ms;
    uint16_t source_age_ms;
    bool valid;
    bool delay_compensated;
} AppGimbal_TargetEstimate_t;
```

生命周期：

```c
int AppGimbalTarget_Init(void);
int AppGimbalTarget_DeInit(void);
int AppGimbalTarget_SelfTest(void);
int AppGimbalTarget_UpdateVision(const AppGimbal_Snapshot_t *snapshot);
int AppGimbalTarget_Propagate(uint32_t now_ms);
int AppGimbalTarget_GetEstimate(AppGimbal_TargetEstimate_t *estimate);
```

### 11.3 失效条件

- 视觉超过 100 ms 未更新；
- IMU 历史断裂；
- 目标射线投影到相机后方或 `ray.z` 太小；
- 相机参数未校准；
- 相对四元数非单位或数值非有限；
- 时间戳回退或视觉序号异常。

失效时发布事件或返回错误，由 App 状态机决定进入短时保持还是安全停机。

## 12. 运动提示门控

### 12.1 原则

云台完成 5 s 校准后，应默认认为可能运动。只有 App 明确确认机械静止时才开放在线 bias 学习。

### 12.2 `motion_expected=true` 条件

满足任一条件立即置 true：

- 状态进入 `MOTOR_ARMED`、`TRACKING` 或 `TARGET_LOST_HOLD`；
- 视觉误差超过死区；
- 目标角速度非零；
- 电机电流命令非零；
- 任一电机反馈速度超过静止阈值；
- 正在使能、启动、制动、换向或禁用；
- BMI088 检测到明显角速度；
- 底座可能运动或外部扰动状态未知。

调用必须发生在第一条非零电机命令之前。

### 12.3 `motion_expected=false` 条件

以下条件连续满足 500～1000 ms 才允许置 false：

- 两轴目标角速度均在死区内；
- 两轴电流命令接近零；
- 两轴反馈速度低于静止阈值；
- 不处于启动、制动、换向或故障恢复；
- IMU 加速度和角速度通过传感器静止判据；
- 视觉目标处于死区，或系统明确处于失能静止状态。

任何条件失效立即重新置 true，并丢弃未完成的温漂观测窗口。

## 13. 云台状态机落地

### 13.1 正常路径

```text
BOOT
 -> SELF_TEST
 -> IMU_CALIBRATING
 -> MOTION_SELF_TEST
 -> STANDBY
 -> MOTOR_ARMED
 -> TRACKING
 -> TARGET_LOST_HOLD
 -> TRACKING / STANDBY
```

### 13.2 转换条件

| From | To | 必要条件 | 动作 |
|---|---|---|---|
| IMU_CALIBRATING | STANDBY | IMU ready、CAN健康、双电机在线且失能 | 保持零命令 |
| STANDBY | MOTOR_ARMED | 启动请求、校准有效、目标/人工许可、无故障 | 先置 motion true，再依次使能双轴 |
| MOTOR_ARMED | TRACKING | 双轴反馈 enabled、新鲜有效视觉目标 | 清控制器积分，建立预测目标 |
| TRACKING | TARGET_LOST_HOLD | 视觉目标无效但未超过短时保持门槛 | 使用惯性目标短时传播，限制目标速率 |
| TARGET_LOST_HOLD | TRACKING | 新目标通过序号和置信度检查 | 用新视觉校正预测状态，平滑接管 |
| TARGET_LOST_HOLD | STANDBY | 超过保持时间 | 目标速率和电流斜坡归零，确认后失能 |
| 任意活动状态 | SAFE_STOP | IMU/CAN/电机 stale、调度超限、通信故障 | 清积分、零命令、周期 Disable |
| 任意状态 | FAULT | 电机故障锁存、算法数值故障 | 锁存，禁止自动重新使能 |

### 13.3 使能顺序

1. 确认两轴新鲜反馈且 `disable_confirmed=true`。
2. 设置 `Attitude_SetMotionExpected(true)`。
3. 清空控制器积分和历史命令。
4. 发送 yaw Enable，等待反馈确认。
5. 发送 pitch Enable，等待反馈确认。
6. 在两轴均确认 enabled 前禁止发送非零电流。

任一步超时进入 SAFE_STOP，不自动重试无限次数。

### 13.4 上电动作自检

IMU 静态校准完成、CAN 健康且双电机在线并确认失能后，进入一次性 `MOTION_SELF_TEST`：

```text
yaw 左 10 deg -> yaw 右 10 deg -> yaw 回原位
pitch 上 10 deg -> pitch 下 10 deg -> pitch 回原位
双轴确认失能 -> STANDBY
```

- 自检使用 QD4310 单圈角反馈相对上电原位做短距离回绕计算，不使用绝对欧拉角闭环；OLED 上的 roll/pitch/yaw 只用于姿态显示和诊断。
- 每次只使能当前被测轴，另一轴保持失能；运动命令使用不超过 5 rpm 的低速模式。
- 任一轴相对原位绝对偏移超过 15 deg、单段超过 2 s、250 ms 内无可辨识进展、反馈 stale、CAN 异常或电机 fault 时立即双轴 Disable 并进入安全状态。
- 每个目标到达后先发零速并等待速度与角度稳定，再进入下一步；最终必须由新鲜反馈确认双轴失能。
- `GIMBAL_POWER_ON_SELF_TEST_ENABLED` 是独立编译门控。该自检是用户明确要求的受限 bring-up 例外，不开放视觉跟踪电流输出，也不表示 Phase 4～7 已完成。

## 14. 串级控制器

### 14.1 文件

新增：

```text
App/app_gimbal_control.h
App/app_gimbal_control.c
```

只依赖 App 快照、目标估计、姿态角速度和 QD4310 Module 公共接口，不直接访问 BSP。

### 14.2 外环

首版只实现比例位置外环：

```text
target_rate = clamp(kp_position * predicted_angle_error,
                    -max_target_rate,
                    +max_target_rate)
```

原因：

- 预测目标已经在 IMU 频率传播；
- 视觉误差差分受帧率和延迟抖动影响；
- 初版加入 D 项容易与角速度内环重复阻尼。

只有完成延迟抖动测试后，才允许增加限幅、低通后的视觉 D 项。

### 14.3 内环

每轴使用 PI 与 back-calculation 抗饱和：

```text
rate_error = target_rate - measured_rate
unsaturated_current = kp_rate * rate_error + integral
current_command = clamp(unsaturated_current, -current_limit, current_limit)
integral += (ki_rate * rate_error
             + kaw * (current_command - unsaturated_current)) * dt
integral = clamp(integral, -integral_limit, integral_limit)
```

必须具备：

- 电流限幅；
- 电流变化率限制；
- 目标角速度限幅；
- 积分限幅；
- 输出饱和抗积分累积；
- 状态退出和目标丢失清积分；
- 正负方向独立验证；
- 非有限数检查。

### 14.4 控制更新与命令下发

- 每个新 IMU 样本更新角速度测量和控制器状态。
- QD4310 命令按 5 ms 周期发送最新电流目标。
- 若两个电机命令不能在同一周期成功排队，本周期不得只更新单轴后长期保持不一致；记录 BUSY 并在下一周期重试。
- 如果第一轴已发送而第二轴发送失败，立即请求 SAFE_STOP；下一服务周期优先发送双轴零命令或 Disable，不继续正常跟踪。
- 连续 BUSY 超过门槛进入 SAFE_STOP。

### 14.5 首次台架限制

首次闭环不直接使用配置最大值 `0.20 A`。增加独立 bring-up 限制：

```text
initial current limit <= 0.05 A
initial target rate <= 10 deg/s
target rate slew <= 50 deg/s^2
```

这些是首轮安全上限，不是最终比赛参数。只有确认方向、反馈和急停后才逐步提高。

## 15. 机械限位与编码器

- 机械限位优先使用 QD4310 编码器连续角，而不是 BMI088 绝对 yaw。
- 当前 `angle_rad` 是否为单圈值必须通过协议和实机确认。
- 若为单圈值，新增 App 层 unwrap 状态，换向跨零时必须有测试。
- 接近软限位时逐步降低允许目标速率和电流。
- 输出饱和或限位激活时，位置外环和速率内环积分不得继续累积。
- 编码器跳变、角度不连续或机械范围未配置时禁止进入 TRACKING。

## 16. 参数组织

新增 `Config/config_gimbal.h`，按类别组织：

```text
安装与相机：extrinsic quaternion、fx、fy、方向符号
时间：history window、target hold、stale limits
外环：position kp、deadband、max rate、rate slew
内环：yaw/pitch kp、ki、kaw、integral limit
输出：bring-up current、normal current、current slew
静止门控：motor speed、command、IMU threshold、confirm time
机械：yaw/pitch min/max、slowdown zone
```

规则：

- 参数名必须包含单位，例如 `_DPS`、`_A`、`_MS`、`_PX`。
- 未标定参数具有 `*_VALID` 编译或运行门控。
- 不在 App 源文件中散落 magic number。
- 不把初次 bring-up 参数直接覆盖成比赛参数；保留明确配置级别。

## 17. 调度与 WCET

### 17.1 当前风险

当前声明：

```text
Event       60 us
IMU        650 us
IMU Service 80 us
-----------------
Total      790 us / 800 us
```

因此禁止直接再注册一个 500 Hz Control 任务。

### 17.2 首选集成方式

在 `imu_read_task()` 得到新样本后顺序执行：

```text
calculate actual dt
Attitude_Update
update gyro-only history
update snapshot
propagate target
update control state
store latest motor command
```

QD4310 任务只在 5 ms 命令周期发送已计算命令。

这样保证控制计算与新 IMU 样本同相位，避免额外任务释放抖动。

### 17.3 实施门槛

Phase 0 必须先测量当前真实 WCET：

- `Imu_Service`
- `imu_read_task`
- `Attitude_Update`
- `Qd4310_Service`
- 整个 1 ms 调度窗口

新增算法后要求：

- 单任务预算不超过 700 us；
- 1 ms 窗口最坏值不超过 800 us；
- 每个任务预算至少高于实测最大值 30%；
- 30 分钟正常运行 `tick_missed == 0`、`window_overruns == 0`。

若余量不足，按以下顺序优化：

1. 视觉射线和新帧校正只在新视觉 sequence 到达时计算。
2. 电机命令编码和发送保持 5 ms，而不是 2 ms。
3. OLED、UART、诊断任务保持可延后。
4. 测量并优化重复 `sqrtf`、`atan2f` 和四元数归一化。
5. 必要时把低频重力校正与高频 gyro history 拆成多速率路径。

禁止通过提高 800 us 窗口上限掩盖超时，除非重新完成全系统时序审计。

## 18. 分阶段实施计划

### Phase 0：基线和时序测量

变更范围：测试、遥测和文档，不改变电机行为。

任务：

- 确认 HEAD 为已构建基线或建立新功能分支。
- 记录当前任务 max WCET、窗口 max、tick miss、RAM/Flash。
- 确认双电机仍保持 Disable。
- 冻结相机帧率、典型/最大 `source_age_ms`、UART 传输时间。

验收：形成基线表，30 分钟无调度超限。

建议提交：

```text
测试(system): 记录云台控制前时序基线
```

### Phase 1：IMU 时间戳和真实 dt

变更：

```text
Module/imu.h
Module/imu.c
System/sys_time.h
System/sys_time.c
App/app_gimbal_runtime.c
Module/attitude.h
Test/test_attitude.c
```

任务：

- 给 IMU 样本增加时间字段。
- 增加有界一致性的 `SysTime_GetStamp()`。
- gyro 转换成功时原子提交时间和 sequence。
- App 用 counter 差计算实际 dt。
- 对时间异常、sequence 跳号和首帧建立确定行为。
- 增加由 App 维护的显式静止许可；运动许可、加速度不可信或 gyro 超限时清空校准窗口。

验收：

- 合成 1.5～2.5 ms 抖动积分误差不劣于固定 2 ms 基线。
- 丢失样本不会悄悄按 2 ms 积分。
- 时间回绕测试通过。
- `motion_expected=true` 时任何角速度样本都不能推进启动 bias 校准。
- 记录纯六轴 IMU 无法区分恒定低速 yaw 与恒定 bias 的已知边界。
- 电机仍保持 Disable。

建议提交：

```text
修复(algo): 使用真实IMU采样周期推进姿态
```

### Phase 2：gyro-only 历史与相对旋转

变更：

```text
Module/attitude_history.c/.h
Module/attitude.c/.h
Module/attitude_profile.c
Test/test_attitude.c
tools/attitude_reference.py
```

任务：

- 实现固定容量历史。
- 使用 bias/scale 修正角速度，并以相邻样本梯形积分更新累计四元数。
- 实现相对旋转查询、插值、年龄和回绕检查。
- 历史完全独立于绝对欧拉角和 stationary 置零。

验收：

- 20/50/100 ms 单轴匀速查询误差 <= 0.05 deg。
- 50 ms 角加速和换向误差 <= 0.10 deg。
- yaw/pitch 组合旋转结果与双精度参考误差 <= 0.15 deg。
- 旧于历史窗口返回 `ERR_RANGE`。
- 电机仍保持 Disable。

建议提交：

```text
新功能(algo): 增加BMI088短时相对旋转历史
```

### Phase 3：视觉时间对齐和惯性传播

变更：

```text
App/app_gimbal_types.h
App/app_gimbal_vision.c
App/app_gimbal_target.c/.h
Config/config_gimbal.h
Test/test_vision_comm.c
新增目标传播测试
```

任务：

- 保留视觉源年龄与接收时间。
- 冻结相机内参和安装旋转门控。
- 实现视觉射线、历史相对旋转和当前误差输出。
- 重复 sequence 不重复校正。
- 历史不足时安全降级并计数。

验收：

- 固定目标、20/50/100 ms 视觉延迟下，补偿后角误差 <= 0.20 deg。
- 未补偿基线和补偿结果同时输出，证明延迟误差显著下降。
- 时间字段缺失、超龄、乱序、重复和 wrap 均有测试。
- 未配置相机参数时无法进入 MOTOR_ARMED。
- 电机仍保持 Disable。

建议提交：

```text
新功能(app): 增加视觉时延惯性补偿
```

### Phase 4：状态机与运动门控

变更：

```text
App/app_gimbal_runtime.c
App/app_gimbal_runtime_services.c
App/app_gimbal_types.h
System/sys_event.h
Test/test_app.c
```

任务：

- 实现 STANDBY、MOTOR_ARMED、TRACKING、TARGET_LOST_HOLD 转换。
- 用视觉、命令、电机速度和过渡状态维护 `motion_expected`。
- 建立使能确认、超时、目标丢失和重新捕获路径。
- 本阶段允许 Enable 流程测试，但非零电流仍编译门控关闭。

验收：

- 每条合法和非法转换均有确定性测试。
- 第一条运动命令之前已设置 motion true。
- 低速 0.2～1.0 dps 运动不会进入 bias 学习。
- 停止确认不足时不得置 motion false。
- 故障后不会自动重新使能。

建议提交：

```text
新功能(app): 落地云台跟踪状态机与运动门控
```

### Phase 5：双轴串级控制器

变更：

```text
App/app_gimbal_control.c/.h
App/app_gimbal_runtime.c
App/app_gimbal_types.h
Config/config_gimbal.h
新增控制器确定性测试
```

任务：

- 实现位置 P 外环、速率 PI 内环和 back-calculation。
- 增加限速、限流、积分限幅、输出斜率和清积分。
- 首次仅运行纯软件输入/输出测试，不发送非零电流。

验收：

- 阶跃、斜坡、饱和、反向、目标丢失和重捕获测试通过。
- 输出永不超过 bring-up 限制。
- 非有限输入立即返回错误并清输出。
- 各轴方向由测试向量明确。

建议提交：

```text
新功能(algo): 实现云台位置外环与角速度内环
```

### Phase 6：运行时接入与调度优化

变更：

```text
App/app_gimbal_runtime.c
App/app_scheduler.*（仅在测量证明必要时）
App/app_telemetry.*
Config/config_params.h
```

任务：

- 将控制计算绑定到新 IMU 样本。
- 按 5 ms 下发最新双轴电流目标。
- 增加补偿命中率、历史 miss、目标年龄、输出饱和和 WCET 遥测。
- 根据实测更新任务预算，不凭估计修改。

验收：

- INCLUDE_TESTS 和 Debug 构建零错误、零新增警告。
- 控制启用但电机输出门控关闭时，30 分钟无 tick miss/window overrun。
- 最坏窗口 <= 800 us，任务预算保留 >=30% 余量。

建议提交：

```text
重构(app): 集成云台多速率控制任务
```

### Phase 7：低能量电机台架

前提：

- 独立急停和机械防护就绪；
- 电机方向、反馈方向和编码器语义确认；
- 云台架空或低惯量脱载；
- bring-up 电流上限不超过 0.05 A。

顺序：

1. 单独 yaw，固定 pitch。
2. 单独 pitch，固定 yaw。
3. 验证正负方向和急停。
4. 只开速率 P，逐步增加阻尼。
5. 加入小 Ki，验证饱和恢复。
6. 开位置外环，使用小角度阶跃。
7. 双轴组合运动。
8. 目标丢失、重捕获和通信故障。

验收：

- 无正反馈、失控、持续高频振荡或机械撞限位。
- 急停后电流命令立即归零并持续发送 Disable。
- 拔除视觉不产生历史积分冲击。
- 拔除 IMU/CAN 或电机反馈超时进入 SAFE_STOP。

建议提交：

```text
测试(algo): 固化云台低能量闭环参数
```

### Phase 8：视觉延迟和参数整定

任务：

- 记录视觉曝光、处理、UART 和 MCU 接收延迟分布。
- 对比关闭/开启惯性补偿的启动延迟、峰值误差和收敛时间。
- 完成 X/Y gyro scale、相机内参和安装四元数标定。
- 根据最大角速度评估 gyro 量程与带宽。
- 完成机械限位和编码器连续角验证。

最终再决定是否：

- 将 gyro 量程改为 +/-500 或 +/-1000 dps；
- 降低 gyro 带宽或增加低延迟低通/陷波；
- 启用可信的温漂先验；
- 在外环增加受限 D 项或目标运动模型。

建议提交：

```text
调参提交按项目允许类型选择，例如：
修复(algo): 完成云台双轴标定与延迟补偿整定
```

### Phase 9：最终构建与交付

- 运行全部主机回归和固件测试。
- 使用 CCS Project MCP `buildProject` 构建 `3519_Base` Debug。
- 不调用 gmake。
- 核对 map 中 Flash/RAM 和历史缓冲占用。
- 记录任务 WCET、控制周期、视觉延迟、丢帧、饱和和故障计数。
- 更新本文参数状态和已知边界。
- 使用过 CCS MCP 后按项目要求精确清理对应 proxy，并报告残留数量。

建议提交：

```text
文档(algo): 完成云台控制验收记录
```

## 19. 测试矩阵

### 19.1 时间与历史

| 场景 | 输入 | 期望 |
|---|---|---|
| 正常 500 Hz | 2 ms 连续样本 | dt 正确，历史连续 |
| 周期抖动 | 1.5～2.5 ms | 按实际 dt 积分 |
| 样本跳号 | sequence +2 | 记录丢样，历史失效 |
| counter 回绕 | 跨 65535 | 相邻 dt 正确 |
| ms 回绕 | 跨 UINT32_MAX | 历史年龄比较正确 |
| 历史超龄 | 请求 > window | `ERR_RANGE` |
| 未覆盖 | 启动后立即查询 | `ERR_BUSY` |

### 19.2 上电校准

| 场景 | 期望 |
|---|---|
| 任意静止倾角 | 完整 5 s 后 ready |
| `motion_expected=true`，包括恒定慢速旋转 | 校准窗口持续重置，不进入 ready |
| 未提供外部静止许可的恒定低速 yaw | 标记为六轴 IMU 不可观测场景，不宣称自动识别 |
| 电机未确认失能 | 不允许完成校准 |
| 加速度冲击 | 清空窗口并重新计时 |
| sequence 跳号或 dt 异常 | 清空窗口并报告时序错误 |

### 19.3 相对旋转

| 场景 | 指标 |
|---|---|
| 50 dps yaw，50 ms | 相对角误差 <= 0.05 deg |
| 50 dps pitch，100 ms | 相对角误差 <= 0.05 deg |
| 角加速启动 | 误差 <= 0.10 deg |
| 正反换向 | 无符号跳变，误差 <= 0.10 deg |
| yaw + pitch 组合 | 四元数角误差 <= 0.15 deg |
| stationary=false/true 切换 | gyro-only 历史不被置零 |

### 19.4 视觉延迟补偿

| 场景 | 期望 |
|---|---|
| 固定目标、20 ms 延迟 | 当前误差正确传播 |
| 固定目标、50 ms 延迟 | 补偿误差 <= 0.20 deg |
| 固定目标、100 ms 延迟 | 补偿误差 <= 0.30 deg |
| 延迟抖动 | 无命令尖峰 |
| 重复序号 | 不重复校正 |
| 乱序/超龄 | 丢弃或降级，不控制 |
| 平移视差 | 标记算法边界，由视觉纠正 |

### 19.5 控制器

- 零误差输出零命令。
- 正负误差产生正确方向命令。
- 输出达到限幅后积分不继续增长。
- 解除饱和后无长时间反向冲击。
- 目标丢失时目标速率和电流按斜率归零。
- 重新捕获时不保留旧积分。
- 单轴故障使双轴进入安全策略，不允许另一轴继续无约束跟踪。

### 19.6 故障注入

- IMU stale > 10 ms。
- 电机反馈 stale > 20 ms。
- 视觉 stale > 100 ms。
- CAN bus-off 和 recovering。
- QD4310 fault latch。
- 调度 task budget overrun/window overrun。
- 历史缓冲时间断裂。
- 非有限数、相机参数无效、四元数失范。
- 命令队列连续 BUSY。

### 19.7 上电动作自检

- yaw 左/右/原位和 pitch 上/下/原位的完整顺序。
- 上电原位接近 `0/2pi` 回绕时，10 deg 相对角仍连续。
- Enable/Disable 未确认、无运动进展、方向误差增大、单段超时和超过 15 deg 硬限制。
- 任一轴 fault、stale 或 CAN 异常立即失败，另一轴不得继续动作。
- 完成后两轴均为 disabled confirmed，OLED 保留 PASS 与姿态数据。

## 20. 遥测与调参数据

调参构建至少输出以下字段，正常比赛构建可关闭或降频：

```text
vision_error_raw_x/y
vision_source_age_ms
vision_error_compensated_yaw/pitch
delay_compensation_hit/miss
imu_rate_yaw/pitch
target_rate_yaw/pitch
rate_error_yaw/pitch
current_unsaturated_yaw/pitch
current_command_yaw/pitch
controller_integral_yaw/pitch
motor_speed_yaw/pitch
motor_angle_yaw/pitch
gimbal_state
motion_expected
task max WCET / window max
```

遥测不得阻塞控制任务；队列满允许丢诊断帧，不允许等待。

## 21. 软件验收门槛

- 全部新增 C 测试通过。
- Python 参考模型覆盖真实 dt、历史查询和视觉延迟传播。
- TI Arm Clang Debug 构建零错误、零新增警告。
- 所有函数、文件、命名、入口检查和返回值满足 `CODING_STANDARD.md`。
- 禁止 API 扫描无新增 busy-wait、blocking DriverLib、`printf`、递归或动态内存。
- 历史缓冲无越界，timestamp 和 sequence wrap 测试通过。
- 电机输出编译门控关闭时，完整控制计算运行 30 分钟无调度超限。

## 22. 实机验收门槛

以下为首轮建议值，必须记录原始数据；若硬件噪声基线不支持，应先分析原因而不是放宽全部门槛。

- 上电任意静止倾角下 5 s 校准成功。
- App 标记运动期间，0.5 dps 连续微动不被 bias 学习吞掉。
- 视觉延迟 50 ms 时，开启补偿相对关闭补偿的启动峰值误差至少下降 50%。
- 固定靶面小角度阶跃无持续振荡，2 s 内进入目标死区。
- 目标短时丢失后输出平滑，无电流尖峰。
- 重新捕获无明显旧积分反向冲击。
- 30 分钟运行 `tick_missed == 0`、`window_overruns == 0`。
- IMU、CAN、视觉或电机任一关键故障均进入 SAFE_STOP。
- 急停、失能和断电路径均经过人工验证。

## 23. 回滚与提交策略

- 每个 Phase 单独提交，禁止把时间戳、控制器和电机使能混在一个不可回滚提交中。
- Phase 1～3 全程保持电机 Disable。
- Phase 4 只验证 Enable/Disable 状态，不发送非零电流。
- Phase 5～6 默认保留 `GIMBAL_OUTPUT_ENABLED=0U` 编译门控。
- 只有 Phase 7 台架条件满足后才打开非零输出。
- 上电动作自检是独立低速、限角、一次性例外；不得复用该门控绕过 Phase 7 开启常规跟踪输出。
- 任一阶段构建或回归失败，回滚本阶段提交，不回滚前一阶段已验证基础设施。
- 禁止对 main/dev 使用 force push。

## 24. 实施前必须确认的信息

1. BMI088 相对相机的安装方向或可测量的固定安装旋转。
2. 图像 X/Y 正方向、相机坐标约定和误差是否已减去光心。
3. 相机分辨率、水平/垂直视场角或标定得到的 `fx/fy`。
4. `source_age_ms` 的严格起止定义，是否包含曝光、算法、排队和发送时间。
5. MaixCAM 实际帧率和延迟最大值/99% 分位。
6. yaw/pitch 电机正方向与 BMI088 测量符号。
7. QD4310 `angle_rad` 是单圈还是多圈，零点和回绕规则。
8. 云台机械 yaw/pitch 范围和安全减速区。
9. 可接受最大角速度、电流和加速度。
10. 是否存在底盘平移；若存在，允许忽略视差的距离和工况范围。

上述信息未冻结前，可以完成 Phase 0～2；Phase 3 只能使用测试配置；Phase 7 不得开始。

## 25. 明确不做

- 不用 BMI088 推断首次视觉观测前的目标方向。
- 不把绝对 yaw 当作长期目标方向。
- 不用当前角速度乘固定延迟替代历史积分。
- 不直接相减欧拉角处理两轴大角度运动。
- 不在运动期间自动学习 gyro bias。
- 不在 App 中直接访问 BSP 或 DriverLib。
- 不在未确认方向时发送非零电流。
- 不通过放大调度窗口、提高电流限制或增加大延迟滤波掩盖基础问题。
- 不在未实测 X/Y scale、安装旋转和相机内参时声明二维补偿完成。

## 26. 最终交付物

- `Module/imu.*`：带时间语义的 IMU 样本。
- `Module/attitude_history.*`：gyro-only 相对旋转历史。
- `Module/attitude.*`：公开相对旋转查询。
- `App/app_gimbal_target.*`：视觉时延补偿和目标传播。
- `App/app_gimbal_control.*`：双轴串级控制器。
- `App/app_gimbal_runtime.*`：完整状态机、运动门控和多速率接入。
- `Config/config_gimbal.h`：经过门控的相机、安装、控制和机械参数。
- C/Python 确定性回归。
- CCS Debug 构建结果、map 内存记录和 WCET 记录。
- 低能量台架、视觉延迟、目标丢失和故障注入验收记录。
- 更新后的接线、参数、已知边界和比赛启用清单。
