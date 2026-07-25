# Drive / Drive-Dual Profile 选择

## 1. 当前编译入口

工程通过 `Config/config_params.h` 的一个应用级宏同时选择 runtime 功能、CAN、UART telemetry 和姿态行为：

```c
/* 默认单车/传感器调试模式。 */
#define APP_ACTIVE_PROFILE APP_PROFILE_DRIVE

/* 双轴 CAN/QD4310 联调模式。 */
#define APP_ACTIVE_PROFILE APP_PROFILE_DRIVE_DUAL
```

只修改 `APP_ACTIVE_PROFILE`，其余开关由同一文件派生。修改后必须使用 CCS Project MCP `buildProject` 重新构建，禁止直接调用 gmake；Profile 切换本身不需要修改 SysConfig。

## 2. 派生行为

| 项目 | Drive（默认） | Drive-Dual |
|---|---|---|
| 应用宏 | `APP_PROFILE_DRIVE` | `APP_PROFILE_DRIVE_DUAL` |
| 姿态宏 | `ATTITUDE_PROFILE_DRIVE` | `ATTITUDE_PROFILE_DRIVE_DUAL` |
| CAN/QD4310 任务 | 关闭 | 开启 |
| 车辆状态 UART JustFloat | 开启 | 关闭 |
| 上电静止校准 | 5 s | 5 s |
| 运动提示影响 bias | 不改变 Drive 基线 | 运动时冻结在线 bias/零角速率约束 |
| 主要用途 | 传感器、线阵、编码器与姿态调试 | 双轴电机通信和后续运动控制 |

Drive-Dual 只启用双轴通信与运动友好的姿态行为，不代表视觉闭环、目标丢失策略或位置控制器已经默认接入。

## 3. 运动提示

Drive-Dual 下，App 在发出任何可能导致机构运动的命令前必须调用：

```c
int ret = Attitude_SetMotionExpected(true);
if (ret != ERR_OK) {
    return ret;
}
```

该调用会立即退出 stationary 状态并冻结在线 bias/温漂静止窗口，同时保留陀螺积分和角速度输出，避免低速真实运动被学习成 bias。

只有视觉误差、目标角速度、电机反馈或编码器速度均稳定接近零，并且不处于启动、制动或换向时，App 才可调用：

```c
int ret = Attitude_SetMotionExpected(false);
if (ret != ERR_OK) {
    return ret;
}
```

解除运动提示不会立即恢复 bias 学习；传感器仍需重新满足静止置信度和时间门槛。

## 4. 角速度接口

控制器使用 `Attitude_GetAngularRate()` 获取 bias/温漂/scale 修正后的角速度：

```c
Attitude_Vector_t angular_rate_dps;
int ret = Attitude_GetAngularRate(&angular_rate_dps);
```

定义为：

```text
angular_rate = gyro_scale * (gyro_raw - effective_bias)
```

上电校准完成前接口返回 `ERR_BUSY`。输出不做零角速度强制置零，适合后续角速度控制，但仍需按 IMU 与机构坐标系完成轴向/符号核对。

## 5. 状态核对

`Attitude_GetStatus()` 提供 `active_profile` 与 `motion_expected`。运行前应检查：

- Drive：`active_profile == ATTITUDE_PROFILE_DRIVE`。
- Drive-Dual：`active_profile == ATTITUDE_PROFILE_DRIVE_DUAL`。
- 任何闭环动作前：`ready == true`，并且 App 已正确维护 `motion_expected`。

## 6. 切换清单

### Drive

1. 设置 `APP_ACTIVE_PROFILE` 为 `APP_PROFILE_DRIVE`。
2. 重新构建 `3519_Base` Debug。
3. 上电静止 5 s，确认车辆状态 UART JustFloat 的姿态与循迹有效位。
4. 核对双编码器、线阵和 OLED，不要求 CAN 电机在线。

### Drive-Dual

1. 设置 `APP_ACTIVE_PROFILE` 为 `APP_PROFILE_DRIVE_DUAL`。
2. 按 `MCP2551_ADAPTATION.md` 与 `CAN_IMPLEMENTATION.md` 完成电气和协议门禁。
3. 先只验证 Disable、反馈、掉线和 bus-off，不直接使能电机。
4. 确认 App 在动作前/稳定停止后正确维护 `motion_expected`。
5. 低能量验证低速、换向、反馈超时和急停，再逐步接入上层闭环。

## 7. 验证边界

- Drive 姿态、静止、温漂和比例因子离线回归已有历史验证基础。
- Drive-Dual 的运动提示行为可防止低速微动被静止约束吞没。
- 实机电机振动、安装坐标、机械间隙、视觉时延和闭环稳定性仍需单独验收。

相关文档：`ATTITUDE_ALGORITHM.md`、`VISION_GIMBAL_BMI088_REFERENCE.md`、`GIMBAL_CONTROL_EXECUTION_PLAN.md`。
