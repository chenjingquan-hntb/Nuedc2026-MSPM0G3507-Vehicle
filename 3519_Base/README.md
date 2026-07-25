# 3519_Base

基于 TI MSPM0G3519SPMR（Cortex-M0+、PM/LQFP-64）的多模块嵌入式固件。工程由 MSPM0G3507 版本迁移而来，保留 App → Module → BSP → DriverLib 分层，并已接入 BMI088、双 QEI 编码器、八路线阵、OLED、四按键菜单、CAN/QD4310、双 UART、事件系统和合作式调度器。

## 四按键菜单

四键映射为 PB5 上、PB10 下、PB23 确认、PB11 返回，均为内部上拉、低电平有效。
主菜单中的 `MODULE CAL/INIT`（模块校准与初始化）包含：

- `LINE CALIBRATION`：依次采集白底和黑线，每阶段显示 64 点采集进度。
- `IMU ATTITUDE`：校准期间显示进度，完成后显示 roll、pitch、yaw 和静止/运动状态。

## 当前基线

| 项目 | 当前值 |
|---|---|
| CCS 工程 | `3519_Base` |
| 目标器件 | `MSPM0G3519SPMR`，PM/LQFP-64 |
| SDK | MSPM0 SDK 2.10.00.04 |
| 编译器 | TI Arm Clang 5.1.1 LTS |
| SysConfig | 1.28.0 |
| Debug 优化 | `-O2 -Wall` |
| 输出 | `Debug/3519_Base.out` |
| 最近迁移构建 | 2026-07-23，CCS Project MCP，0 error / 0 warning |

`empty.syscfg` 是外设和 pin-mux 的唯一配置真源。不要手工修改它，也不要修改 `Debug/ti_msp_dl_config.c/.h`；所有 SysConfig 变更必须通过 CCS SysConfig MCP 完成。

## 工程结构

```text
3519_Base/
├── App/            应用状态机、健康监测、调度、策略与快照
├── Module/         IMU、姿态、编码器、线阵、OLED、QD4310、视觉通信
├── BSP/            SPI、I2C、UART、CAN、ADC/多路复用、QEI、看门狗
├── System/         事件、调试、系统节拍与微秒计时
├── Config/         板级映射、参数与统一错误码
├── Test/           主机/固件侧确定性测试入口
├── docs/           当前设计、接线、校准、验收与路线文档
├── tools/          姿态参考模型与 BMI088 标定脚本
├── references/     实测标定数据与器件原始资料
├── targetConfigs/  MSPM0G3519 调试目标配置
├── empty.syscfg    SysConfig 配置真源
├── main.c          启动与主循环入口
└── isr.c           ISR 集中入口
```

`Debug/` 是 CCS 生成目录，不纳入版本控制。

## 配置与运行模式

`Config/config_params.h` 中的 `APP_ACTIVE_PROFILE` 选择运行模式：

- `APP_PROFILE_DRIVE`：当前默认。CAN 关闭，车辆状态 UART telemetry 开启，姿态使用小车 Profile。
- `APP_PROFILE_DRIVE_DUAL`：启用 CAN/QD4310，关闭车辆状态 UART telemetry，姿态使用双轴/运动 Profile。

修改 Profile 后必须通过 CCS Project MCP 重新构建，并核对硬件安全条件。Profile 只决定编译期功能组合，不替代上板自检和电机急停措施。

## 构建与调试

1. 在 CCS 工作区打开 `3519_Base`。
2. 使用 Project MCP 的 `buildProject` 构建 Debug 配置；禁止直接运行 gmake。
3. 使用 `.theia/launch.json` 中的 `3519_Base` / XDS110 配置启动调试。
4. 调试中修改源码后，执行 build → `loadProgram(Debug/3519_Base.out)` → continue；不要用 restart 代替重新加载。
5. UART 参数和引脚必须先以 SysConfig 与[最终接线审计](docs/G3519_LQFP64_PIN_AUDIT.md)为准。

## 文档入口

- [文档索引](docs/README.md)
- [当前软件架构](docs/ARCHITECTURE.md)
- [MSPM0G3519 最终接线与迁移审计](docs/G3519_LQFP64_PIN_AUDIT.md)
- [编码规范](docs/CODING_STANDARD.md)
- [CAN/QD4310 当前实现](docs/CAN_IMPLEMENTATION.md)
- [BMI088 姿态算法](docs/ATTITUDE_ALGORITHM.md)
- [车辆状态串口遥测协议](docs/VEHICLE_STATUS_TELEMETRY.md)
- [原始资料与实测数据](references/README.md)

## 当前验证边界

- 3519 迁移、双 QEI 和完整工程已通过 2026-07-23 的 CCS 构建。
- 代码构建不能替代 3.3 V/5 V 电平、CAN 终端、编码器方向、传感器安装方向和电机急停的实机验证。
- 唯一有效的 MCU 接线依据是 `docs/G3519_LQFP64_PIN_AUDIT.md`；历史 3507/LaunchPad 接线不再适用。
