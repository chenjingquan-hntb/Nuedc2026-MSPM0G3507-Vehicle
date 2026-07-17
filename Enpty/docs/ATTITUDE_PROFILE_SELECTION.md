# 小车/云台应用与姿态 Profile 选择

## 1. 快速选择

工程共享同一套姿态校准、四元数、重力校正、温漂和比例因子代码，通过一个应用级编译宏同时选择 runtime、CAN、UART 遥测和姿态行为。

编辑 `Config/config_params.h`：

```c
/* 小车：保留车辆 runtime 和静止零漂约束。 */
#define APP_ACTIVE_PROFILE APP_PROFILE_VEHICLE

/* 云台：当前开发选择，启用 CAN、关闭 JustFloat。 */
#define APP_ACTIVE_PROFILE APP_PROFILE_GIMBAL
```

比赛切换时只修改 `APP_ACTIVE_PROFILE`，其余开关由 `config_params.h` 自动派生，随后使用 CCS `buildProject` 重新构建。禁止直接调用 gmake，也不需要修改 SysConfig。

## 2. Profile 行为

| 项目 | 小车 Profile | 云台 Profile |
|---|---|---|
| 应用编译值 | `APP_PROFILE_VEHICLE` | `APP_PROFILE_GIMBAL` |
| 姿态派生值 | `ATTITUDE_PROFILE_VEHICLE` | `ATTITUDE_PROFILE_GIMBAL` |
| CAN | 关闭 | 启用 |
| 同 UART JustFloat | 启用 | 关闭 |
| 当前开发选择 | 否 | 是 |
| 上电静止校准 | 5 s | 5 s |
| 自动静止检测 | 启用 | 启用 |
| 零角速率约束 | 按现有传感器判据启用 | 仅在 App 解除运动提示后启用 |
| 在线 bias 学习 | 静止候选期间启用 | App 声明静止且传感器确认静止后启用 |
| 运动提示默认值 | 记录但不影响算法 | `true`，安全冻结在线 bias |
| 主要用途 | 车体姿态、静止零漂抑制 | 视觉位置外环 + IMU 角速度内环 |

小车 Profile 忽略运动提示对算法行为的影响，因此切换功能不会改变现有车辆基线。

## 3. 云台 App 接入

云台 Profile 必须由 App 根据视觉命令和电机状态维护运动提示。

### 3.1 开始运动

在下发电机命令前调用：

```c
int ret = Attitude_SetMotionExpected(true);
if (ret != ERR_OK) {
    return ret;
}
```

该调用使 stationary 立即退出，冻结在线 bias 与温漂静止窗口，同时保留正常陀螺积分和角速度反馈。立即退出避免第一段低速微动被原有 0.5 s 迟滞吞掉。

### 3.2 确认静止

仅当以下条件持续满足约 0.5～1 s 后，App 才可调用：

```c
int ret = Attitude_SetMotionExpected(false);
if (ret != ERR_OK) {
    return ret;
}
```

推荐条件：

- 视觉 X/Y 偏差处于死区；
- 目标角速度接近零；
- 电机输出或编码器速度接近零；
- 云台不处于启动、制动或换向过程。

解除提示不会立即学习 bias。传感器仍需通过原有静止置信度确认，确认完成后才恢复 bias 学习。

## 4. 角速度内环接口

云台控制器通过以下接口读取实时角速度：

```c
Attitude_Vector_t angular_rate_dps;
int ret = Attitude_GetAngularRate(&angular_rate_dps);
if (ret != ERR_OK) {
    return ret;
}
```

接口输出定义为：

```text
angular_rate = gyro_scale * (gyro_raw - effective_bias)
```

其中 `effective_bias` 已包含当前有效温度模型。输出不应用零角速率置零，适合直接作为云台角速度内环测量值。

上电 5 s 校准完成前接口返回 `ERR_BUSY`。

## 5. 状态检查

`Attitude_GetStatus()` 新增以下字段：

- `active_profile`：当前编译 Profile；
- `motion_expected`：App 最近设置的运动提示。

云台进入闭环前应确认：

```text
status.ready == true
status.active_profile == ATTITUDE_PROFILE_GIMBAL
```

小车构建应确认 `active_profile == ATTITUDE_PROFILE_VEHICLE`。

## 6. 安全默认行为

姿态模块单独初始化时，云台 Profile 默认保持 `motion_expected=true`。这样即使云台 App 尚未接入，也不会在未知运动条件下把真实低速角速度学习成 bias。

`AppGimbalRuntime_Init()` 在电机保持失能的启动和校准阶段显式设置 `motion_expected=false`，让传感器静止判据完成 5 s 校准。后续任何电机动作仍必须先设置为 `true`，稳定停止后才允许恢复为 `false`。

## 7. 比赛切换检查清单

### 7.1 选择小车

1. 设置 `APP_ACTIVE_PROFILE` 为 `APP_PROFILE_VEHICLE`。
2. 使用 CCS 重新构建 Debug/比赛配置。
3. 确认状态字段报告小车 Profile。
4. 上电静止 5 s 后检查姿态和串口数据。

### 7.2 选择云台

1. 设置 `APP_ACTIVE_PROFILE` 为 `APP_PROFILE_GIMBAL`。
2. 确认云台 App 在电机命令前设置 `motion_expected=true`。
3. 确认稳定停止后才设置 `motion_expected=false`。
4. 使用 `Attitude_GetAngularRate()` 驱动角速度内环。
5. 使用 CCS 重新构建并验证状态字段。
6. 执行低速微动、换向、目标丢失和重新捕获测试。

## 8. 已验证范围

- 小车 Profile 的既有姿态、静止、宽带噪声、温漂和比例因子回归保持通过。
- 云台 Profile 合成 `0.5 deg/s` 持续 4 s 微动未被静止约束吞掉。
- 上述微动期间 bias 保持冻结，校正角速度与输入真值一致。

离线回归不替代实机电机振动、视觉延迟、机械间隙和安装坐标测试。

## 9. 相关文档

- [BMI088 姿态解算设计](ATTITUDE_ALGORITHM.md)
- [视觉二维云台与 BMI088 融合控制参考](VISION_GIMBAL_BMI088_REFERENCE.md)
- [BMI088 长时间验收流程](BMI088_LONG_TERM_ACCEPTANCE.md)
