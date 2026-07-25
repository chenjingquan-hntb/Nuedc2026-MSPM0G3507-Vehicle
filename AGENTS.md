<!-- DO NOT EDIT - This part is automatically generated. -->

# Agent Guidelines

## CCStudio IDE Installation Directory

CCStudio IDE is installed at `D:/TICCS`. Save it as `{ccs-install-dir}` for the session — scripts and tools will need it.

## MANDATORY Pre-Task Requirement (DO NOT SKIP)

**CRITICAL - NO EXCEPTIONS**: Before ANY CCS/Texas Instruments-related task (even simple ones), you MUST read `D:/TICCS/ccs/theia/resources/ai/CCS.md`. This file includes information on how to interact with CCS as well as device-specific information (UART backchannel pins, LED setup, transmit best practices, etc.).

Do NOT call any ccs-project, ccs-debug, ccs-sysconfig, or ccs-serial MCP tools until CCS.md has been read.


<!-- DO NOT EDIT - This part is automatically generated. -->

<!-- User instructions should be added below this line -->

## CCS MCP Process Cleanup (MANDATORY)

- After finishing any use of the CCS project, debug, SysConfig, or serial MCP server, terminate the corresponding `mcp-server-proxy.js` processes before ending the task.
- Match only CCS MCP proxy processes whose command line contains `D:/TICCS/.../mcp-server-proxy.js` with server name `project`, `debug`, `sysconfig`, or `serial`; never terminate CCS IDE, debugger, or unrelated Node.js processes.
- Verify the cleanup by enumerating matching processes again and report any remaining process count to the user.

## Project Overview

This workspace contains an embedded firmware project for the **TI MSPM0G3519SPMR** (Cortex-M0+, PM/LQFP-64) on a custom controller board.

### Project: 3519_Base

A DriverLib-based CCS managed project migrated from MSPM0G3507 to MSPM0G3519.

| Item | Detail |
|------|--------|
| Device | MSPM0G3519SPMR (Cortex-M0+, PM/LQFP-64, little-endian) |
| SDK | MSPM0 SDK 2.10.00.04 (`D:/TICCS/mspm0_sdk_2_10_00_04`) |
| Compiler | TI Arm Clang (ticlang) 5.1.1.LTS |
| SysConfig | 1.28.0 |
| Build system | CCS managed build (GNU Make) |
| Optimization | `-O2` (Debug config) |
| Output | `Debug/3519_Base.out` (ELF) |

### Current Peripherals

- **BMI088**: SPI1 on PB7/PB8/PB9, software CS on PB6/PB27
- **OLED**: I2C1 on PB2/PB3
- **CAN/QD4310**: MCAN0 on PA12/PA13 through an external 3.3 V-compatible CAN transceiver
- **Debug/VOFA UART**: UART0 on PA10/PA11; **MaixCAM UART**: UART1 on PA8/PA9
- **Line sensor**: ADC on PA25, mux address on PA31/PA28/PB1
- **Dual QEI encoders**: TIMG8 on PA1/PA0 and TIMG9 on PA3/PA2
- **LED**: PB22; **SWD**: PA19/PA20
- **Clock**: 80 MHz MCLK/HSCLK; MCAN uses 40 MHz SYSPLL1

### SysConfig

The `.syscfg` file (`empty.syscfg`) is the single source of truth for peripheral configuration. It generates `ti_msp_dl_config.c` and `ti_msp_dl_config.h` into the `Debug/` directory. **Never edit `.syscfg` directly** — use the SysConfig MCP server.

### Debug Probes

`.theia/launch.json` contains one `3519_Base` configuration using the Texas Instruments XDS110 USB Debug Probe.

Only one debug session can run at a time.

### Key Paths

- SDK: `D:/TICCS/mspm0_sdk_2_10_00_04`
- SysConfig: `D:/TICCS/ccs/utils/sysconfig_1.28.0`
- Compiler: `D:/TICCS/ccs/tools/compiler/ti-cgt-armllvm_5.1.1.LTS`
- Hardware/pin authority: `3519_Base/docs/G3519_LQFP64_PIN_AUDIT.md`
- CCS AI resources: `D:/TICCS/ccs/theia/resources/ai`

### Build & Debug Workflow

1. **Build**: Use `buildProject` (project MCP) — never invoke gmake directly
2. **Debug**: Use `debugProject` or `launch` (debug MCP) with the `3519_Base` configuration
3. **After code changes during debug**: build → `loadProgram` (path to `Debug/3519_Base.out`) → `continue`. Do NOT use `restart` — it won't pick up the new binary.
4. **Serial**: Use `connectToTIDevices` (115200/8N1 default). Check SysConfig UART config first if the project has UART configured.

---

## Coding Standard (MANDATORY)

**Full specification**: `3519_Base/docs/CODING_STANDARD.md` — all rules below are MUST, no exceptions.

### Architecture (top-down only)

```
App (state machine / scheduler / strategy / health)
 ├── Module (IMU, attitude, encoder, line sensor, OLED, QD4310, vision)
 │     └── BSP (SPI, I2C, UART, CAN, ADC/mux, QEI, watchdog)
 └── System (event, debug, tick, time)
```

- App → Module → BSP → DriverLib (strict one-way)
- Peer modules communicate via **events/messages** (`Event_Publish` / `Event_Subscribe`), never direct function calls
- Module layer MUST NEVER call `DL_xxx` directly — always through BSP wrappers
- Before writing new BSP interfaces, ask the user first

### Naming (enforced)

| Kind | Format | Example |
|------|--------|---------|
| Global function | `Module_Verb_Noun` | `Motor_SetSpeed()` |
| Static function | `verb_noun` (snake_case) | `update_pid()` |
| Global variable | `G_module_description` | `G_motor_target_speed` — never in `.h` |
| Local variable | `description_modifier` | `current_speed` |
| Macro | `MODULE_DESCRIPTION` | `MOTOR_MAX_SPEED` |
| Enum/Struct type | `Module_Category_t` | `Motor_State_t` |
| Local constant | `k_description` | `k_pid_kp` |

### Function rules

- Every function returns `int` (error code), never `void` (except ISR, callbacks, `_Init`)
- Max 5 parameters, max 60 lines per function, max 500 lines per file
- Mandatory entry checks in fixed order: **parameter → range → state → logic**
- Comment **why**, not what. Use `/** @brief @param @retval @note @warning */` format

### Error codes (Config/config_errors.h)

```
ERR_OK=0, ERR_PARAM=-1, ERR_RANGE=-2, ERR_NOT_INIT=-3, ERR_TIMEOUT=-4, ERR_BUSY=-5
ERR_FAULT=-10, ERR_NACK=-11, ERR_CRC=-12
ERR_COMM_LOST=-20, ERR_COMM_PARSE=-21
ERR_STRATEGY=-30, ERR_TIMING=-31
```

### ISR rules

- All ISRs in `isr.c`, all callbacks in respective BSP files
- ISR ≤ 5μs, NO floating-point, NO printf/Debug_Log, NO blocking
- ISR does 3 things: read HW registers → update flags/buffers → publish event

### Module lifecycle (every Module/BSP module)

```c
int Xxx_Init(void);       // HW init + state init
int Xxx_DeInit(void);     // Release resources, return to safe state
int Xxx_SelfTest(void);   // Verify HW connection & communication
```

### Forbidden

- `delay_ms()` / busy-wait loops — use timer callbacks
- Direct `DL_xxx` calls from Module/App layer
- Cross-layer or peer-layer `#include`
- `goto`, recursion, VLA, `printf`/`sprintf` (use `Debug_Log`)
- Hardcoded pin numbers — define in `config_board.h`
- Ignored return values — must check or explicitly `(void)`
- `--force push` to dev/main

### Commit format (Conventional Commits)

```
<type>(<scope>): <subject>
```
- type: 新功能 / 修复 / 文档 / 重构 / 测试
- scope: bsp / driver / app / algo / system / docs
- Branch: feat/<scope>-<desc> | fix/<scope>-<desc> | docs/<desc>
