# MSPM0G3507 工程引脚与外设资源分配

> 用户确认日期：2026-07-18  
> 目标板：LP-MSPM0G3507  
> 本文是项目引脚分配的本地权威记录；SysConfig 配置与硬件接线应以本文为基线核对。

## 1. 现有引脚占用

| 功能 | 外设 | 引脚 |
|---|---|---|
| BMI088 SPI | SPI1 | PB7 MISO、PB8 MOSI、PB9 SCLK |
| BMI088 片选 | GPIO | PB6 CS1_A、PB27 CS2_G |
| OLED | I2C1 | PB2 SCL、PB3 SDA |
| CAN | CANFD0 | PA12 TX、PA13 RX |
| 指示灯 | GPIO | PB22 |
| 调参/VOFA | UART0 | PA0 TX、PA1 RX |
| 1 ms 系统定时器 | TIMG12 | 无外部引脚 |
| SWD | DEBUGSS | PA19 SWDIO、PA20 SWCLK |

### 现有配置注意事项

- `VOFA` 使用 PA0/PA1，不是 XDS110 虚拟串口使用的 PA10/PA11。
- PA0/PA1 属于开漏型引脚。调参串口使用时，J19/J20 应配置为 3.3 V 上拉，并断开 PA0 的 J4 LED 跳线。
- PB27 同时通过 J7 连接板载 RGB 绿灯。PB27 作为 BMI088 片选时建议断开 J7。

## 2. 新增与预留引脚分配

| 模块 | 信号 | 外设/通道 | MCU 引脚 | LaunchPad 位置/要求 |
|---|---|---|---|---|
| MaixCAM | MCU TX → Camera RX | UART1_TX | PA8 | BP pin 4 |
| MaixCAM | MCU RX ← Camera TX | UART1_RX | PA9 | BP pin 3；J14 切到 `[2:3]` |
| 蓝牙/Zigbee 预留 | MCU TX | UART2_TX | PB15 | BP pin 17 |
| 蓝牙/Zigbee 预留 | MCU RX | UART2_RX | PB16 | BP pin 11 |
| 8 路巡线 | 模拟输出 | ADC0 A2 | PA25 | BP pin 2；输入必须为 0～VDDA |
| 8 路巡线 | 地址 S0 | GPIO | PA31 | BP pin 37 |
| 8 路巡线 | 地址 S1 | GPIO | PA28 | BP pin 38 |
| 8 路巡线 | 地址 S2 | GPIO | PB1 | BP pin 39 |
| 舵机 1 | PWM | TIMA1 CCP0 | PA15 | BP pin 30 |
| 舵机 2 | PWM | TIMA1 CCP1 | PA16 | BP pin 29；J15 默认 `[1:2]` |
| TB6612 A 路 | PWMA | TIMA0 CCP2 | PB12 | BP pin 12/19 是同一根 MCU 信号，只接其中一个 |
| TB6612 B 路 | PWMB | TIMA0 CCP3 | PB13 | BP pin 35 |
| TB6612 A 路 | AIN1 | GPIO | PB17 | BP pin 18 |
| TB6612 A 路 | AIN2 | GPIO | PB18 | BP pin 25 |
| TB6612 B 路 | BIN1 | GPIO | PB19 | BP pin 23 |
| TB6612 B 路 | BIN2 | GPIO | PB20 | BP pin 36 |
| 编码器 1 | A 相 | TIMG8 QEI CCP0 | PA29 | J12 pin 1 |
| 编码器 1 | B 相 | TIMG8 QEI CCP1 | PA30 | J12 pin 2 |
| 编码器 2 | A 相 | TIMG7 CCP0 捕获 | PA26 | BP pin 5；断开 J18 |
| 编码器 2 | B 相 | TIMG7 CCP1 捕获 | PA27 | BP pin 8；断开 J17 |
| TB6612 可选 | STBY | GPIO | PB4 | BP pin 40；仅当模块未自行上拉时需要 |

调参串口继续沿用现有 `VOFA/UART0/PA0-PA1`。MaixCAM 使用独立的 UART1，不与 VOFA 共用串口。

## 3. 资源结论

- 两路舵机放在 TIMA1，共享约 50 Hz 周期。
- 两路直流电机 PWM 放在 TIMA0，共享电机 PWM 周期，与舵机定时器分离。
- MSPM0G3507 只有 TIMG8 支持硬件 QEI：
  - 编码器 1 完全使用 TIMG8 硬件 QEI；
  - 编码器 2 使用 TIMG7 双通道边沿捕获，在软件中进行方向和计数译码；
  - 若两路编码器都要求硬件 QEI，需要增加外部编码器计数器或更换 MCU。
- 蓝牙与 Zigbee 按二选一设计，共用 UART2/PB15/PB16。若要求两者同时独立工作，需要重新释放 UART3；其可用引脚会与 OLED、CAN、ADC、编码器或电机 PWM 方案发生冲突。
- 舵机和电机必须外部供电并与 LaunchPad 共地，不得从 MCU 3.3 V 引脚直接供电。
- 所有通信与编码器信号必须使用 3.3 V 逻辑电平。

## 4. MaixCAM 接线摘要

| MaixCAM | MSPM0G3507 | 说明 |
|---|---|---|
| RX | PA8 / UART1_TX | BP pin 4 |
| TX | PA9 / UART1_RX | BP pin 3，J14 切到 `[2:3]` |
| GND | LaunchPad GND | 必须共地 |
| 电源 | 外部稳压电源 | 按 MaixCAM 型号确认电压与峰值电流 |

## 5. 配置维护规则

- `empty.syscfg` 是外设配置的唯一事实来源，必须通过 SysConfig MCP 修改和保存，禁止直接编辑。
- 修改 SysConfig 后，应再次对照本文检查外设实例、引脚、DMA 通道、跳线冲突和电源要求。
- 新增硬件前先检查本表，避免复用已占用的 MCU 引脚或定时器通道。
