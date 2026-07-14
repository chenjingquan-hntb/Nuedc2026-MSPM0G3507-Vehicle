# SSD1315 OLED 适配设计

## 目标

在 LP-MSPM0G3507 上通过 I2C 驱动 0.96 寸 128x64 四针 SSD1315 OLED，并以 10 Hz 左右刷新 BMI088 当前六轴未滤波测量值（加速度 mg、角速度 dps）。

## 硬件连接

| OLED | LaunchPad | 说明 |
|---|---|---|
| GND | GND | 共地 |
| VCC | 3V3 | 保证板载 I2C 上拉不超过 MCU 电平 |
| SCL | PB2 / BoosterPack pin 9 | SysConfig `OLEDI2C` 的 I2C1 SCL |
| SDA | PB3 / BoosterPack pin 10 | SysConfig `OLEDI2C` 的 I2C1 SDA |

- 模块默认 7 位地址为 `0x3C`。
- SCL/SDA 板载 4.7 kOhm 上拉，四针板带上电复位电路，不增加 RESET GPIO。
- SSD1315 规定 I2C 时钟周期不小于 2.5 us，因此总线使用 400 kHz Fast Mode。

## 分层设计

### App

- 复用 `main.c` 中 2 ms 更新的 `G_imu_accel` 和 `G_imu_gyro` 缓存。
- 1 ms 调用 `Oled_Service()`，只推进一次非阻塞状态转换。
- 100 ms 构造 `Oled_ImuData_t` 并调用 `Oled_ShowImuRaw()`。
- App 同时依赖 IMU 与 OLED，两个 Module 不直接包含或调用对方。

### Module

- `Module/oled.c/.h`：SSD1315 初始化、1024-byte 帧缓冲、页面刷新状态机和生命周期。
- `Module/oled_font.c/.h`：只读 5x7 ASCII 字形与查表函数。
- 命令事务使用控制字节 `0x00`，页面数据事务使用控制字节 `0x40`。
- 初始化和刷新均异步；任何 NACK、仲裁丢失或超时向 App 返回工程统一错误码。

### BSP

计划新增 `BSP/bsp_i2c.c/.h`，只封装 DriverLib：

```c
int BSP_I2C_Init(void);
int BSP_I2C_DeInit(void);
int BSP_I2C_SelfTest(void);
int BSP_I2C_WriteAsync(uint8_t address, const uint8_t *data,
                       uint16_t length);
int BSP_I2C_GetResult(void);
int BSP_I2C_Abort(void);
void BSP_I2C_IRQHandler(void);
```

- TX FIFO 初次最多装入 8 byte，后续由 TX FIFO trigger 回调补充。
- `BSP_I2C_GetResult()` 返回 `ERR_BUSY`、`ERR_OK`、`ERR_NACK` 或 `ERR_FAULT`。
- Module 按 1 ms 服务次数执行 50 ms 软件超时，超时后调用 `BSP_I2C_Abort()`。

### ISR

- 新增根目录 `isr.c`，只定义 `OLEDI2C_INST_IRQHandler()` 并转交 `BSP_I2C_IRQHandler()`。
- DriverLib 状态读取、FIFO 补充和标志更新全部在 BSP 回调中完成；ISR 不做浮点、日志或阻塞操作。

## 显示布局

使用 6x8 单色字符，每行对应一个 OLED page：

```text
BMI088 RAW
AX +00000.0
AY +00000.0
AZ +00000.0
GX +0000.0
GY +0000.0
GZ +0000.0
A:mg G:dps
```

- 不使用 `printf`/`sprintf`；实现定长一位小数格式化并对异常值显示 `ERR`。
- 新帧在 RAM 中完成后再请求刷新，I2C 正在发送的 page 会先复制到 129-byte 稳定发送缓冲，避免渲染与 ISR 并发修改。

## 刷新时序

每个 page 分为两个异步事务：

1. `0x00, 0xB0 + page, 0x00, 0x10` 设置 page 和列地址。
2. `0x40` 加 128 byte GDDRAM 数据。

完整 8-page 帧在线路上的理论时间约 24 ms；使用 1 ms 服务状态机后不会阻塞合作式调度器，100 ms 刷新周期保留充足裕量。

## 测试与验收

- 正常路径：OLED 显示 BMI088 六轴当前测量值，数值与 UART CSV 缓存一致。
- 边界：正负满量程、零值、NaN、未初始化、刷新忙、I2C NACK、仲裁丢失和超时。
- 静态检查：Module 不含 `DL_` 调用，不含 `sprintf`/忙等待；函数 <= 60 行、文件 <= 500 行。
- 独立审查：编码后由子代理检查分层、ISR、内存、时序和错误传播。
- 构建：最终使用 CCS Project MCP `buildProject` 构建 `Enpty` Debug。

## 当前验证边界

当前 CCS 未检测到连接设备，因此只能完成 SysConfig、源码审查和编译链接。OLED ACK、点亮方向、实际刷新耗时及 BMI088 实时数值显示仍需连接硬件后验证。
