# MSPM0G3519 LQFP-64 最终接线与迁移审计

> 状态：迁移完成
> 审计日期：2026-07-23
> 目标工程：`3519_Base`
> 目标器件：`MSPM0G3519SPMR`，PM（LQFP-64）封装
> 原器件：`MSPM0G3507SPMR`，PM（LQFP-64）封装

## 1. 唯一有效依据

本文是 `3519_Base` 当前版本唯一有效的 MCU 接线依据。历史 MSPM0G3507/LaunchPad
接线表以及 PA0/PA1 调试串口、PA29/PA30 单编码器等旧分配均已失效并已移除。

`empty.syscfg` 是外设和引脚复用的配置真源；本文用于原理图、线束和上板核对。
不要手工修改 `Debug/ti_msp_dl_config.c` 或 `Debug/ti_msp_dl_config.h`。

## 2. Pin-to-pin 结论

在两颗芯片都使用 PM/LQFP-64 封装的前提下，MSPM0G3507 与 MSPM0G3519 的
1～64 号封装焊盘排列一致，GPIO、电源、复位和 SWD 可按 pin-to-pin 替换。
因此原有模块不需要整体改线，G3519 增加的片上资源不会自动改变既有焊盘连接。

该结论只适用于 PM/LQFP-64 料号。采购和焊接前必须确认芯片完整料号为
`MSPM0G3519SPMR` 或同封装的等价订货形式；其他封装不能套用本文物理脚号。

## 3. 系统与调试引脚

| 类别 | 信号 | MCU 引脚 | PM64 物理脚 | 接线要求 |
|---|---|---:|---:|---|
| 电源 | VDD | VDD | 40 | 接 3.3V，并按数据手册就近去耦 |
| 地 | VSS | VSS | 41 | 接系统地 |
| 内核稳压 | VCORE | VCORE | 32 | 仅接规定的 VCORE 去耦电容，不作外部供电 |
| 复位 | NRST | NRST | 38 | 接下载器复位及板级复位网络 |
| SWD | SWDIO | PA19 | 12 | 接调试器 SWDIO |
| SWD | SWCLK | PA20 | 13 | 接调试器 SWCLK |

所有外设必须与 MCU 共地。调试接口还应引出 3.3V 电压参考和 GND，但不要由两个
电源源同时反向给板卡供电。

## 4. 最终模块接线

| 模块 | 信号 | 外设功能 | MCU 引脚 | PM64 物理脚 | 迁移结果 |
|---|---|---|---:|---:|---|
| BMI088 | MISO | SPI1 MISO | PB7 | 59 | 保持不变 |
| BMI088 | MOSI | SPI1 MOSI | PB8 | 60 | 保持不变 |
| BMI088 | SCLK | SPI1 SCLK | PB9 | 61 | 保持不变 |
| BMI088 | Accel CS | GPIO 输出 | PB6 | 58 | 保持不变，启动默认高电平 |
| BMI088 | Gyro CS | GPIO 输出 | PB27 | 29 | 保持不变，启动默认高电平 |
| OLED | SCL | I2C1 SCL | PB2 | 50 | 保持不变 |
| OLED | SDA | I2C1 SDA | PB3 | 51 | 保持不变 |
| 双电机驱动 | CAN TX | MCAN0 TX | PA12 | 5 | 保持不变，连接 CAN 收发器 TXD |
| 双电机驱动 | CAN RX | MCAN0 RX | PA13 | 6 | 保持不变，连接 CAN 收发器 RXD |
| 调试/VOFA | TX | UART0 TX | PA10 | 56 | 保持不变 |
| 调试/VOFA | RX | UART0 RX | PA11 | 57 | 保持不变 |
| MaixCAM | MCU TX | UART1 TX | PA8 | 54 | 保持不变，接 MaixCAM RX |
| MaixCAM | MCU RX | UART1 RX | PA9 | 55 | 保持不变，接 MaixCAM TX |
| 线阵传感器 | 模拟输出 | ADC 输入 | PA25 | 26 | 保持不变 |
| 线阵传感器 | MUX AD0 | GPIO 输出 | PA31 | 39 | 保持不变 |
| 线阵传感器 | MUX AD1 | GPIO 输出 | PA28 | 35 | 保持不变 |
| 线阵传感器 | MUX AD2 | GPIO 输出 | PB1 | 48 | 保持不变 |
| 状态指示 | LED | GPIO 输出 | PB22 | 21 | 保持不变 |
| 菜单按键 | 上 | GPIO 输入/内部上拉 | PB5 | 53 | 低电平有效 |
| 菜单按键 | 下 | GPIO 输入/内部上拉 | PB10 | 62 | 低电平有效 |
| 菜单按键 | 确认 | GPIO 输入/内部上拉 | PB23 | 22 | 低电平有效 |
| 菜单按键 | 返回 | GPIO 输入/内部上拉 | PB11 | 63 | 低电平有效 |

CANH/CANL 不能直接连接 PA12/PA13，必须经过 3.3V 逻辑兼容的 CAN 收发器，并按
总线拓扑配置终端电阻。I2C 上拉应接 3.3V；ADC 输入不得超过器件允许的模拟输入范围。

## 5. 双正交编码器接线

这是本次相对旧单编码器方案的实际接线变更。两路均使用独立硬件 QEI，自由运行
16 位计数器，由 App 以 1 ms 周期采样并在软件中处理 65536 回绕。

| 编码器 | 信号 | QEI 外设 | MCU 引脚 | PM64 物理脚 | 连接 |
|---|---|---|---:|---:|---|
| 左编码器 | A / PHA | TIMG8 CCP0 | PA1 | 34 | 接左编码器 A 相 |
| 左编码器 | B / PHB | TIMG8 CCP1 | PA0 | 33 | 接左编码器 B 相 |
| 右编码器 | A / PHA | TIMG9 CCP0 | PA3 | 43 | 接右编码器 A 相 |
| 右编码器 | B / PHB | TIMG9 CCP1 | PA2 | 42 | 接右编码器 B 相 |

左右方向分别由以下宏修正：

`Config/config_board.h`

`ENCODER_LEFT_DIRECTION_SIGN` 及 `ENCODER_RIGHT_DIRECTION_SIGN` 的合法值为 `1`
或 `-1`。上板后若某一路机械正转计数为负，只修改对应宏，不要为修正机械方向而
随意交换已经定版的 A/B 线。

## 6. 编码器电平要求

1. 编码器 A/B 四路信号推荐全部使用 3.3V 逻辑。
2. PA0、PA1 为 5V-tolerant ODIO；PA2、PA3 是标准 GPIO，不能直接承受 5V 推挽输出。
3. 若右编码器输出为 5V 推挽，必须在 PA2/PA3 前增加可靠的电平转换或分压整形。
4. 若编码器为开漏/开集电极输出，四路统一上拉到 3.3V，不要上拉到 5V。
5. 编码器、驱动器和 MCU 必须共地；长线靠近电机功率线时应评估屏蔽、双绞、
   施密特缓冲和 RC 滤波。
6. 1 ms 周期内单路净增量必须落在有符号 16 位可判定范围内；若极限转速可能超过
   32767 count/ms，应提高采样频率或调整计数方案。

## 7. 后续资源分配

四按键菜单使用以下资源，原先候选的 PA29/PA30/PB13/PB14 仍保持释放：

| 资源 | 状态 | 说明 |
|---|---|---|
| PB5 / PB10 | 已分配 | 菜单上/下按键，低电平有效、内部上拉 |
| PB23 / PB11 | 已分配 | 菜单确认/返回按键，低电平有效、内部上拉 |
| PA29 / PA30 | 已释放 | 不再作为菜单按键 |
| PB13 / PB14 | 已释放 | 不再作为菜单按键 |

四个按键应分别连接对应 GPIO 与 GND。若外接按键板包含上拉、下拉或有源电平转换，
必须先确认不会与 MCU 内部上拉冲突；后续重新分配仍须通过 SysConfig MCP 完成。

## 8. 软件适配完成项

- SysConfig 目标已设为 `MSPM0G3519`、`LQFP-64(PM)`。
- TIMG8 与 TIMG9 已配置为两路硬件 QEI，并在初始化后启动计数。
- 已新增 `BSP/bsp_encoder.*` 和 `Module/encoder.*`。
- 左右编码器分别维护周期增量、累计计数和更新序号。
- 已发布 `EVENT_ENCODER_LEFT_UPDATE` 与 `EVENT_ENCODER_RIGHT_UPDATE`。
- App 调度器以 `ENCODER_SERVICE_PERIOD_MS = 1U` 调用 `Encoder_Service()`。
- BMI088 PB6/PB27 软件片选已由 SysConfig 初始化为高电平，并由 BSP 使用生成宏控制。
- 未使用的捕获实例和 GPIO 组已删除；QEI 不再依赖伪“每计数一次”中断。
- PB5、PB10、PB23、PB11 已配置为四个菜单按键输入。
- 已新增 `BSP/bsp_button.*`、`Module/button.*` 与 `App/app_menu.*`。
- 菜单可进入循迹双表面标定和 IMU roll/pitch/yaw 解算显示。
- CCS Project MCP 已成功生成 `Debug/3519_Base.out`，构建结果为 0 error、0 warning。

## 9. 上板验收清单

- [ ] 核对芯片完整料号及 LQFP-64 方向标记，确认 1 脚定位正确。
- [ ] 断电测量 VDD-VSS 是否短路，复核 VCORE 电容和所有去耦器件。
- [ ] 首次上电确认 3.3V、VCORE、NRST 和 SWD 波形/电平正常。
- [ ] 示波器确认 PB6、PB27 上电初始化后均为高电平。
- [ ] 单独旋转左轮，确认只有 TIMG8 计数变化；再单独验证右轮 TIMG9。
- [ ] 正反转测试两路编码器，确认增量符号、累计值和 16 位回绕连续。
- [ ] 实测 PA0～PA3 高电平，特别确认 PA2/PA3 永远不出现 5V。
- [ ] 分别完成 SPI、I2C、CAN、两路 UART、ADC、LED 和 SWD 冒烟测试。
- [ ] 依次按下上、下、确认、返回键，确认 PB5、PB10、PB23、PB11 均只产生一次按键事件。
- [ ] 通过菜单完成白底和黑线两阶段标定，并检查 IMU 姿态页面实时更新。
- [ ] 完成电机运行时的编码器抗干扰测试，并检查 CAN 与编码器是否丢数。
- [ ] 将最终原理图网络名和线束标签与本文逐项对照签字。

## 10. 核对依据

- Texas Instruments, `MSPM0G350x Mixed-Signal Microcontrollers` 数据手册，
  `MSPM0G3507SPMR` 及 PM 64-pin package view。
- Texas Instruments, `MSPM0G351x Mixed-Signal Microcontrollers` 数据手册，
  `MSPM0G3519SPMR` 及 PM 64-pin package view。
- `3519_Base/empty.syscfg` 及其 SysConfig 生成文件。
- `3519_Base/Debug/3519_Base_build.log`。
