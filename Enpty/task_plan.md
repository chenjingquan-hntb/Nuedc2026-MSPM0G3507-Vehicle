# Task Plan: MSPM0G3507 OLED BMI088 Display

## Goal
Configure the LP-MSPM0G3507 I2C pins and implement a standards-compliant layered SSD1315 OLED driver that displays live BMI088 six-axis data, passes an independent code review, and builds successfully in CCS.

## Current Phase
Phase 2 (blocked by SysConfig MCP session state)

## Phases

### Phase 1: Requirements And Project Discovery
- [x] Confirm OLED electrical and protocol requirements
- [x] Read CCS, SDK, board, I2C, and project coding instructions
- [x] Inspect current project interfaces, scheduling, and SysConfig state
- **Status:** complete

### Phase 2: SysConfig Pin And Peripheral Configuration
- [ ] Open `empty.syscfg` through SysConfig MCP
- [ ] Add an I2C controller on PB2/PB3 at 400 kHz
- [ ] Enable required controller interrupts and validate conflicts
- [ ] Save through SysConfig MCP only
- **Status:** blocked

### Phase 3: Layered OLED Implementation
- [ ] Add `BSP/bsp_i2c.c/h`
- [ ] Add SSD1315 display module and compact ASCII font
- [ ] Add centralized I2C ISR entry
- [ ] Integrate non-blocking initialization and dirty-page refresh
- [ ] Display cached BMI088 accelerometer and gyroscope values
- [ ] Add display test stub guarded by `INCLUDE_TESTS`
- **Status:** pending

### Phase 4: Local Static Verification
- [ ] Check architecture dependencies and forbidden APIs
- [ ] Check function/file size, return values, and naming
- [ ] Inspect all diffs for unintended changes
- **Status:** pending

### Phase 5: Independent Review Agent
- [ ] Start review sub-agent after implementation
- [ ] Record findings and fix actionable issues
- [ ] Re-run local static checks
- **Status:** pending

### Phase 6: CCS Build And Final Verification
- [ ] Build `Enpty` with CCS `buildProject`
- [ ] Resolve all errors and warnings
- [ ] Confirm OLED BMI088 six-axis display test path is active
- [ ] Document hardware-only verification limits
- **Status:** pending

## Key Questions
1. Which SysConfig I2C peripheral instance resolves PB2/PB3 in the current project version?
2. Can the display refresh remain non-blocking under the 1 ms cooperative scheduler?
3. How should six signed decimal BMI088 values fit legibly on a 128x64 display?

## Decisions Made
| Decision | Rationale |
|----------|-----------|
| Use PB2/PB3 with 3.3 V OLED supply | Board header mapping and module pull-ups support this wiring without conflicting with BMI088 SPI pins. |
| Use 7-bit address `0x3C` | Vendor `0x78` is the on-wire write address, while DriverLib accepts the 7-bit target address. |
| Use interrupt-driven multi-byte I2C | The controller FIFO is 8 bytes; page transfers are 129 bytes and must not block the 1 ms scheduler. |
| Use page framebuffer and dirty-page refresh | Bounds RAM use to about 1 KiB and avoids unnecessary full-screen transfers. |
| Display integer sensor values | Compact signed values fit six rows and avoid floating-point formatting cost in the display task. |

## Errors Encountered
| Error | Attempt | Resolution |
|-------|---------|------------|
| Previous SysConfig `openFile` calls timed out | 2 | Retry in this implementation session after reloading CCS guidance; use project/SysConfig version diagnostics if it repeats. |
| SysConfig `openFile` timed out during implementation | 1 | Do not repeat unchanged; query active MCP version and file discovery before choosing the next action. |
| SysConfig MCP lists the same file twice and reports stale `selected=true` while configuration tools say no file is open | 2 | Closed the stale session and normalized the path; timeout persisted. Run a CCS baseline build to validate the file and refresh generated state before the third attempt. |
| SysConfig MCP still times out after successful CCS baseline generation | 3 | External IDE/MCP session must be reloaded. Direct `.syscfg` or generated-file edits are prohibited, so implementation cannot safely continue until reload. |
| CCS MCP retry after user-reported configuration fix returns `-32603: fetch failed` for both Project and SysConfig services | resumed audit | Backend transport is still disconnected; wait for CCS MCP services to report connected, then restart Phase 2 from `listFiles`. |

## Notes
- Never edit `empty.syscfg` directly.
- Build only through CCS `buildProject`.
- Review agent must run after implementation and before the final build.
