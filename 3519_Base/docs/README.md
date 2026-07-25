# 文档索引

本目录只保留对 `3519_Base` 当前代码、硬件或后续开发仍有效的资料。外设配置以 `empty.syscfg` 为机器真源，接线以 `G3519_LQFP64_PIN_AUDIT.md` 为人工审计真源。

## 基线与架构

| 文档 | 用途 |
|---|---|
| [ARCHITECTURE.md](ARCHITECTURE.md) | 当前分层、运行时、Profile 与安全边界 |
| [CODING_STANDARD.md](CODING_STANDARD.md) | 强制编码、分层、命名、生命周期和错误码规范 |
| [G3519_LQFP64_PIN_AUDIT.md](G3519_LQFP64_PIN_AUDIT.md) | MSPM0G3519 PM64 最终接线、双 QEI 与迁移核对 |

## 模块实现

| 文档 | 用途 |
|---|---|
| [ATTITUDE_ALGORITHM.md](ATTITUDE_ALGORITHM.md) | BMI088 姿态算法、温漂补偿与可观测性边界 |
| [ATTITUDE_PROFILE_SELECTION.md](ATTITUDE_PROFILE_SELECTION.md) | 小车/双轴运动 Profile 选择与接入 |
| [CAN_IMPLEMENTATION.md](CAN_IMPLEMENTATION.md) | MCAN、QD4310 报文、状态与软件接口 |
| [MCP2551_ADAPTATION.md](MCP2551_ADAPTATION.md) | MCP2551 物理层接线和 5 V/3.3 V 门禁 |
| [OLED_ADAPTATION.md](OLED_ADAPTATION.md) | SSD1315 OLED 的 I2C、分层与异步刷新 |
| [VISION_GIMBAL_BMI088_REFERENCE.md](VISION_GIMBAL_BMI088_REFERENCE.md) | 视觉云台与 BMI088 融合控制参考 |

## 校准与验收

| 文档 | 用途 |
|---|---|
| [BMI088_MOTOR_CALIBRATION.md](BMI088_MOTOR_CALIBRATION.md) | 温漂、比例因子与多圈标定流程 |
| [BMI088_LONG_TERM_ACCEPTANCE.md](BMI088_LONG_TERM_ACCEPTANCE.md) | 5 min 长时采集和验收口径 |
| [MULTI_MODULE_BRINGUP.md](MULTI_MODULE_BRINGUP.md) | 多模块分阶段上板检查与故障注入 |

## 后续路线

| 文档 | 用途 |
|---|---|
| [GIMBAL_CONTROL_EXECUTION_PLAN.md](GIMBAL_CONTROL_EXECUTION_PLAN.md) | 视觉双轴云台闭环的分阶段开发路线；尚未等同于当前已启用功能 |

已完成且被当前源码/文档替代的 CAN、线阵、多模块优化和集成阶段计划已移除，避免把历史“待实现”叙述误当成当前状态。
