# Task Plan: 四按键菜单与模块功能接入

## Goal
在现有固件架构内实现可由四个按键操作的菜单，新增一级项“模块校准与初始化”，并接入循迹模块校准和 IMU 数据解算显示两个可选择功能，完成构建验证。

## Current Phase
Complete

## Phases

### Phase 1: 需求与现状发现
- [x] 核对现有计划、编码规范与工作区状态
- [x] 定位按键、OLED、循迹校准、IMU 解算及 App 调度接口
- [x] 记录架构约束和可复用接口
- **Status:** complete

### Phase 2: 菜单结构设计
- [x] 定义四键语义与菜单状态机候选方案
- [x] 确定事件/模块边界和功能入口
- [x] 取得新增按键 BSP 接口及引脚映射的用户确认
- **Status:** complete

### Phase 3: 实现
- [x] 实现菜单模块及显示
- [x] 接入“模块校准与初始化”一级项
- [x] 接入循迹校准和 IMU 数据解算显示
- [x] 接入 App 调度和按键事件
- **Status:** complete

### Phase 4: 验证与修复
- [x] 静态检查编码规范和层级依赖
- [x] 使用 CCS project MCP 构建工程
- [x] 修复构建问题并复验
- **Status:** complete

### Phase 5: 交付
- [x] 汇总按键操作方式、修改文件和验证结果
- [x] 清理并核验 CCS MCP 代理进程
- **Status:** complete

### Phase 6: 实机无显示/按键无响应修复
- [x] 核对用户实际按键引脚与 SysConfig/生成宏
- [x] 检查 PB5/PB10/PB23/PB11 的资源冲突与上拉配置
- [x] 排查菜单首帧未显示的代码路径
- [x] 修正配置、代码和接线文档
- **Status:** complete

### Phase 7: 重新构建与交付
- [x] 通过 SysConfig MCP 校验并保存
- [x] 通过 CCS Project MCP 构建
- [x] 清理并核验 MCP 代理进程
- [x] 交付实机复测步骤
- **Status:** complete

## Key Questions
1. 工程中四个按键的既有硬件/事件接口和按键语义是什么？
2. 循迹校准与 IMU 解算显示是否已有可复用模块接口？
3. 菜单应作为 App 状态机还是独立 Module，才能符合单向分层与事件通信要求？

## Decisions Made
| Decision | Rationale |
|----------|-----------|
| 先复用现有 BSP/Module 接口，不新增 BSP | 工程规范要求新增 BSP 接口前先征询用户 |
| 建议 PA29/PA30/PB13/PB14 分别作为上/下/确认/返回 | 这四个引脚在最终引脚审计中明确为已释放资源，恰好满足四键需求 |
| 按键建议低电平有效并启用内部上拉 | 常见四键板接法，断线时保持释放态，便于软件消抖 |
| 以用户实物接线 PB5/PB10/PB23/PB11 为最终依据 | 上次引脚方案只是候选，未匹配用户已完成的硬件接线 |

## Errors Encountered
| Error | Attempt | Resolution |
|-------|---------|------------|
| 交付核验从工作区根使用了错误的 `Debug/3519_Base.out` 相对路径 | 1 | 改用工程绝对路径 `3519_Base/Debug/3519_Base.out` 核验，不重复原命令 |
| `INCLUDE_TESTS` 语法检查缺少 CCS 生成的器件宏，触发 `DeviceFamily_XYZ undefined` | 1 | 第二次检查改为加载 `Debug/device.opt`，复用 CCS 构建的器件配置 |
| 从工作区根执行新增源码函数检索时省略了 `3519_Base/` 前缀 | 1 | 改在工程目录执行后续检索 |
| PowerShell 将含双引号的 include 正则解析为未终止字符串 | 1 | 将正则改为 PowerShell 单引号字符串并拆分检查 |
| 完成状态检查在工作区根查找 `task_plan.md`，未包含工程目录 | 1 | 改用 `3519_Base/task_plan.md` 绝对范围重新核验 |
| 更新发现记录时补丁末尾包含空的错误路径 hunk，补丁未应用 | 1 | 删除空 hunk 后只更新实际规划文件 |

## Notes
- `.syscfg` 只允许通过 SysConfig MCP 修改。
- 所有新增代码必须遵循 `docs/CODING_STANDARD.md`。
