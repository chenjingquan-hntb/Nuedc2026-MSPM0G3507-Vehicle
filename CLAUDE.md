<!-- DO NOT EDIT - This part is automatically generated. -->

# Agent Guidelines

## CCStudio IDE Installation Directory

CCStudio IDE is installed at `D:/TICCS`. Save it as `{ccs-install-dir}` for the session — scripts and tools will need it.

## MANDATORY Pre-Task Requirement (DO NOT SKIP)

**CRITICAL - NO EXCEPTIONS**: Before ANY CCS/Texas Instruments-related task (even simple ones), you MUST read `D:/TICCS/ccs/theia/resources/ai/CCS.md`. This file includes information on how to interact with CCS as well as device-specific information (UART backchannel pins, LED setup, transmit best practices, etc.). 

Do NOT call any ccs-project, ccs-debug, ccs-sysconfig, or ccs-serial MCP tools until CCS.md has been read.


<!-- DO NOT EDIT - This part is automatically generated. -->

<!-- User instructions should be added below this line -->

## Project Overview

This workspace contains an embedded firmware project for the **TI MSPM0G3507** (Cortex-M0+), targeting the **LP-MSPM0G3507** LaunchPad.

### Project: Enpty

A DriverLib-based CCS project imported from the MSPM0 SDK empty example.

| Item | Detail |
|------|--------|
| Device | MSPM0G3507 (Cortex-M0+, little-endian) |
| SDK | MSPM0 SDK 2.10.00.04 (`D:/TICCS/mspm0_sdk_2_10_00_04`) |
| Compiler | TI Arm Clang (ticlang) 5.1.1.LTS |
| SysConfig | 1.26.2 |
| Build system | CCS managed build (GNU Make) |
| Optimization | `-O2` (Debug config) |
| Output | `Debug/Enpty.out` (ELF) |

### Current Peripherals

- **LED**: GPIO on PB22 (active-low blinking, ~1 Hz)
- **SPI (BMI088)**: SPI1 on PB7 (MISO) / PB8 (MOSI) / PB9 (SCLK), CS on PB6 (CS1_A) and PB27 (CS2_G)
- **Clock**: PLL configured — SYSOSC → PLL (×10) → /4 → /2 → /2 = 40 MHz HSCLK
- **Debug**: SWD on PA19 (SWDIO) / PA20 (SWCLK)

### SysConfig

The `.syscfg` file (`empty.syscfg`) is the single source of truth for peripheral configuration. It generates `ti_msp_dl_config.c` and `ti_msp_dl_config.h` into the `Debug/` directory. **Never edit `.syscfg` directly** — use the SysConfig MCP server.

### Debug Probes

Two connections are configured in `.theia/launch.json`:
- Texas Instruments XDS110 USB Debug Probe
- SEGGER J-Link Emulator

Only one debug session can run at a time.

### Key Paths

- SDK: `D:/TICCS/mspm0_sdk_2_10_00_04`
- SysConfig: `D:/TICCS/sysconfig_1.26.2`
- Compiler: `D:/TICCS/ti_cgt_arm_llvm_4.0.2.LTS`
- Board docs: `D:/TICCS/ccs/theia/resources/ai/boards/LP-MSPM0G3507/AGENTS.md`
- CCS AI resources: `D:/TICCS/ccs/theia/resources/ai`

### Build & Debug Workflow

1. **Build**: Use `buildProject` (project MCP) — never invoke gmake directly
2. **Debug**: Use `debugProject` or `launch` (debug MCP) with the "Enpty" configuration
3. **After code changes during debug**: build → `loadProgram` (path to `Debug/Enpty.out`) → `continue`. Do NOT use `restart` — it won't pick up the new binary.
4. **Serial**: Use `connectToTIDevices` (115200/8N1 default). Check SysConfig UART config first if the project has UART configured.
