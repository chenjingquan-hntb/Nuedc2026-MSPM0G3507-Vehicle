# Findings & Decisions

## Requirements
- Configure OLED I2C pins through SysConfig MCP.
- Follow App -> Module -> BSP -> DriverLib layering and all mandatory coding rules.
- Display live BMI088 accelerometer X/Y/Z and gyroscope X/Y/Z values on the OLED.
- Run an independent review sub-agent after implementation.
- Build the CCS project and resolve errors/warnings.

## Research Findings
- The four-pin module is 128x64 and uses an SSD1315-compatible command set.
- Module pin order is GND, VCC, SCL, SDA; its SCL/SDA lines have 4.7 kOhm pull-ups to VCC.
- The module must be powered from 3.3 V so the pull-ups remain safe for MSPM0 GPIO.
- Default controller address is 7-bit `0x3C`; the vendor's `0x78` value includes the write bit.
- SSD1315 I2C timing permits a 2.5 us minimum clock cycle, equivalent to 400 kHz maximum.
- GDDRAM contains eight 128-byte pages; D0 is the top pixel within each page byte.
- The four-pin module has an RC reset circuit, so firmware must stage initialization after power stabilization without `delay_ms()`.
- TI's LP-MSPM0G3507 multibyte FIFO interrupt example maps PB2/PB3 to hardware I2C and refills the 8-byte FIFO from TXFIFO interrupts.
- Current BMI088 SPI pins are PB7/PB8/PB9 with PB6/PB27 chip selects, so PB2/PB3 do not overlap.
- `main.c` already owns persistent `G_imu_accel` and `G_imu_gyro` caches, so an App-layer display task can render them without introducing peer Module calls.
- `AppTick_Get()` and `AppTick_CheckElapsed()` support non-blocking OLED power-up and transfer timeout state machines.
- The scheduler has capacity for 16 tasks and requires each callback to return quickly; display transport therefore must be asynchronous.
- The existing TIMG12 ISR is implemented in `System/sys_tick.c`, contrary to the current mandatory centralized-ISR rule. Adding OLED IRQ support provides a contained opportunity to move only the ISR entry into `isr.c` while preserving tick ownership in `sys_tick.c`.
- A baseline CCS build succeeds with zero reported errors; SysConfig CLI 1.28.0 validates and generates the current configuration correctly.
- The SysConfig MCP file list contains the identical `empty.syscfg` entry twice and keeps stale selected state, isolating the failure to MCP session management rather than project syntax.
- No debug session or serial device is currently connected, so final verification can cover build/static behavior but not physical OLED output.

## Technical Decisions
| Decision | Rationale |
|----------|-----------|
| SysConfig instance name `OLED_I2C` | Produces predictable generated macro names and keeps hardware ownership clear. |
| BSP exposes asynchronous write/status operations | Keeps DriverLib out of Module code and prevents scheduler blocking. |
| Display module owns a 1024-byte framebuffer | SSD1315 memory layout maps directly to eight 128-byte pages. |
| Render six labeled integer rows | Labels `AX/AY/AZ/GX/GY/GZ` plus signed integer values fit in 128x64 using a 6x8 font. |
| Refresh at a modest periodic rate | Sensor acquisition remains high rate while display traffic and OLED wear stay bounded. |
| Keep BMI088-to-display formatting in App `main.c` | App already owns the sensor caches; this avoids illegal `display` Module to `imu` Module calls. |
| Move TIMG12 ISR entry to `isr.c` and expose a tick callback | Satisfies centralized ISR ownership without moving timer state out of `sys_tick.c`. |

## Issues Encountered
| Issue | Resolution |
|-------|------------|
| Board notes label PB2/PB3 as I2C0 while the TI example labels them I2C1 | Let SysConfig resolve the physical peripheral and reference only the generated `OLED_I2C_INST` macro. |
| Existing project documentation reports SysConfig 1.26.2 but CCS product references report 1.28.0 | Use the project-resolved SysConfig version and do not change versions unless MCP reports incompatibility. |
| SysConfig `openFile` times out after about 60 seconds rather than returning a validation/version error | Diagnose MCP service/version visibility with read-only project and SysConfig queries before another open attempt. |
| CCS CLI builds the same SysConfig successfully while MCP cannot open it | Treat as MCP session-state failure; never bypass it by editing `.syscfg` directly. |
| Baseline regeneration did not clear the duplicate/stale MCP file registration | Reload CCS Theia/Codex MCP host after saving any user work, then resume from Phase 2. |
| After the reported MCP configuration fix, both CCS Project and SysConfig endpoints return `fetch failed` | The current blocker is backend transport availability, not project/SysConfig content. No CCS operation can proceed until the MCP host reconnects. |

## Resources
- `D:/TICCS/ccs/theia/resources/ai/CCS.md`
- `D:/TICCS/ccs/theia/resources/ai/sdks/MSPM0-SDK/AGENTS.md`
- `D:/TICCS/ccs/theia/resources/ai/sdks/MSPM0-SDK/peripherals/I2C.md`
- `D:/TICCS/ccs/theia/resources/ai/boards/LP-MSPM0G3507/AGENTS.md`
- `D:/TICCS/mspm0_sdk_2_10_00_04/examples/nortos/LP_MSPM0G3507/driverlib/i2c_controller_rw_multibyte_fifo_interrupts/`
- `F:/下载/0.96寸新款4脚白焊好针/`

## Visual/Browser Findings
- Module schematic shows J1 pin 1 GND, pin 2 VCC, pin 3 SCL, pin 4 SDA.
- Module schematic shows 4.7 kOhm bus pull-ups and an RC/diode power-on reset network.
- Mechanical drawing shows the header silkscreen order `GND VCC SCL SDA`.
