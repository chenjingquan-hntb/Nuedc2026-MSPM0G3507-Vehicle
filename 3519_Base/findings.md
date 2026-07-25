# Findings & Decisions

## Requirements
- 实现四按键菜单。
- 新增一级菜单项“模块校准与初始化”。
- 该一级项下可选择“循迹模块校准”和“IMU 数据解算显示”。
- 用户能够通过按键进入、选择、执行与返回。
- 按现有工程计划和强制编码规范实现。
- 修正为用户实际接线：PB5 上、PB10 下、PB23 确认、PB11 返回。
- 按键未按下时悬空，按下时接地，因此必须启用内部上拉并按低电平有效处理。
- 排查上电后 OLED 完全无显示，不仅修正按键映射。

## Research Findings
- 工作区包含大规模、已暂存的 `Enpty` → `3519_Base` 迁移和新增文件；这些均视为用户既有改动，实施时只触碰本任务直接相关文件。
- 旧目录的 `task_plan.md`、`findings.md`、`progress.md` 处于已暂存删除状态，需从 Git 索引读取以恢复“按计划”的上下文。
- 当前源代码已有 App、Module、BSP、System 分层，以及 OLED、循迹传感器、IMU/姿态模块；尚未发现独立按键模块文件。
- 旧规划记录的是 OLED/BMI088 显示任务；当前工程已经包含异步 OLED、I2C 和 App 显示调度，因此本任务可在现有显示链路上扩展。
- 全工程搜索未发现 `KEY`/`BUTTON`/按键读取接口；当前 SysConfig 已知 GPIO 实例也只有 LED、线阵复用地址和 BMI088 片选，说明四按键尚未接入。
- `LineSensor_StartCalibration()`、`LineSensor_GetCalibrationState()` 和 `LineSensor_GetCalibration()` 已存在，可直接由 App 菜单流程调用。
- `Attitude_GetEuler()`、`Attitude_GetStatus()` 等姿态接口已存在；现有 App 也已有 IMU/姿态/OLED 数据链路，可复用为实时解算显示。
- 最终引脚审计明确 PA29、PA30、PB13、PB14 已释放，正好可承载四个独立 GPIO 按键，但重新分配前仍须通过 SysConfig 检查 pin-mux。
- 当前 OLED 已有 `Oled_ShowTextPage()` 八行文本接口，可由 App 菜单直接生成文字页面，无需修改 OLED BSP。
- App 调度表当前在默认 Profile 下已接近 16 项容量上限；菜单应合并为一个周期任务，按键服务可在菜单任务内或单独审慎注册。
- SysConfig MCP 已成功新增 `BUTTON_UP`、`BUTTON_DOWN`、`BUTTON_CONFIRM`、`BUTTON_BACK` 四个 GPIO 输入实例。
- 实际映射分别为 PA29/36、PA30/37、PB13/1、PB14/2，均配置内部上拉且无 SysConfig 错误或警告。
- SysConfig 已通过 MCP `save` 持久化并重新生成 `Debug/ti_msp_dl_config.c/.h`。
- CCS managed build 自动发现并编译了新增 App/BSP/Module/Test 源文件，无需手工修改 `.cproject`。
- 2026-07-24 CCS Project MCP 完整 clean build 成功，`errors=[]`，生成 `Debug/3519_Base.out`。
- 实机按键实际使用 PB5/PB10/PB23/PB11，首版固件却读取 PA29/PA30/PB13/PB14；这是按键完全无响应的直接原因。
- 用户接法“不按悬空、按下接地”与当前低电平有效代码一致，但必须由 SysConfig 在四个实际引脚上启用内部上拉。
- 菜单任务当前为 Diagnostic、10 ms、650 us；调度器会在进入 Service/Diagnostic 前依据“当前窗口已耗时 + 声明预算 > 800 us”延后任务。650 us 使菜单只有在前序任务耗时不超过 150 us 时才会运行，存在持续被延后、首帧永远不提交的高风险。
- `AppMenu_Service()` 同时承担 10 ms 按键采样和 OLED 页面生成，导致无法单独降低显示任务预算；应拆分为独立 10 ms Button 任务和 100 ms Menu 任务。

## Technical Decisions
| Decision | Rationale |
|----------|-----------|
| 优先复用现有接口 | 避免未经确认新增 BSP，保持 App → Module → BSP 分层 |
| 菜单状态机放在 App 层 | 菜单负责功能选择和跨模块编排，属于应用状态机职责 |
| 候选四键语义为上、下、确认、返回 | 足以完成一级/二级菜单导航、功能进入与退出 |
| 循迹校准采用两阶段页面 | 先采白底，再采黑线；每阶段由确认键启动并显示采样进度 |
| IMU 页面显示姿态状态及 roll/pitch/yaw | 直接体现“数据解算显示”，并可在未 ready 时显示校准进度 |
| 菜单任务周期 10 ms、OLED 页面周期 100 ms | 30 ms 软件消抖，同时维持原 OLED 刷新负载 |
| 将 Button 与 Menu 调度拆分 | 保证按键采样稳定，并把显示任务预算降到可调度范围，解决首帧可能永久延后 |

## Issues Encountered
| Issue | Resolution |
|-------|------------|
| 工程当前没有按键 BSP 或 SysConfig 实例 | 继续核对引脚审计；若确需新增 BSP，必须先取得用户确认 |
| 新增按键硬件访问不可由 App 直接调用 DriverLib | 需要新增 `BSP/bsp_button.c/h`，并通过 SysConfig MCP 增加四个 GPIO 输入实例 |
| 首版按键映射与用户实物接线不一致 | 以 PB5/PB10/PB23/PB11 为准，通过 SysConfig MCP 重映射并重建 |

## Resources
- `docs/CODING_STANDARD.md`
- `docs/ARCHITECTURE.md`
- `empty.syscfg`

## Visual/Browser Findings
- 本任务暂无视觉或浏览器材料。

## 2026-07-24 Button Wiring Recheck
- SysConfig MCP confirmed the original instances still used PA29/PA30/PB13/PB14.
- The four instances were atomically remapped to PB5/PB10/PB23/PB11.
- All four GPIOs remain inputs with internal pull-up resistors and inversion disabled.
- SysConfig validation returned zero errors and zero warnings, then regenerated the Debug artifacts.
