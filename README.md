# UWB Ranging Firmware -- STM32F103CBT6 + DWM3000

NJU UWB ranging firmware. The tag drives DWM3000 over SPI to execute 4-frame DS-TWR; anchors respond passively. One source tree produces two firmware images: TAG and ANCHOR.

## Hardware

- MCU: STM32F103CBT6 (Cortex-M3, 72 MHz, 128 KB Flash, 20 KB SRAM)
- UWB: DWM3000TR13 (Qorvo DW3110) via SPI1
- Crystal: 8 MHz HSE
- EEPROM: AT24C64 (I2C1, 0x50)
- Debug: ST-Link SWD (PA13/PA14)

## Quick Start

### Build

```bash
make TAG=y                     # Real tag firmware
make ANCHOR=y                  # Real anchor firmware
make TAG=y UWB_STUB_MODE=1     # Stub tag (no RF, test build)
make ANCHOR=y UWB_STUB_MODE=1  # Stub anchor (no RF, test build)
make test                      # Host-based protocol unit tests
```

Shell requirement: Git Bash or MSYS2 (uses `mkdir -p` / `rm -rf`).

### Flash

```bash
openocd -f interface/stlink.cfg -f target/stm32f1x.cfg \
  -c "program build/uwb_tag.elf verify reset exit"
```

### Serial output (TAG USART2, PA2, 115200 8N1)

```
=== UWB Firmware v1.0 ===
Role: TAG (M1)
DWM3000 DEV_ID: 0xDECA0302
DWM3000 configured: CH5
Tag: Ready
$DIST,M1,S1,2.47
$DIST,M1,S2,3.85
$DIST,M1,S3,2.10
$DIST,M1,S4,4.52
```

## Directory Structure

```
stm32_uwb_ranging/
+-- Core/                  # HAL init (main.c, main.h)
+-- Drivers/UWB/           # DWM3000 driver layer
|   +-- dw3000_port.*      # SPI/GPIO/delay/critical-section adaptation
|   +-- deca_port.c        # Qorvo driver platform bridge
|   +-- uwb_radio.*        # DWM3000 init and channel config
|   +-- uwb_twr.*          # DS-TWR state machine (tag 6-state / anchor 3-state)
|   +-- uwb_protocol.h     # Frame format and timestamp codec
|   +-- dw3000_driver/     # Qorvo DW3xxx driver v08.02.02 (from br101/dw3000-decadriver-source)
+-- Application/           # Application layer
|   +-- led_manager.*      # LED non-blocking blink control
|   +-- config_store.*     # AT24C64 EEPROM read/write + CRC32
+-- tag/                   # Tag firmware entry point
+-- anchor/                # Anchor firmware entry point
+-- tests/                 # Host-compiled protocol unit tests
+-- shared/                # Shared config (pin definitions, UWB parameters)
```

## Ranging Protocol

4-frame DS-TWR (Double-Sided Two-Way Ranging); distance computed on the tag:

```
Tag                            Anchor
  +---- Poll (0x21) ----------+
  +---- Response (0x10) ------+
  +---- Final (0x23) ---------+  (carries tag's 3 timestamps)
  +---- Report (0x24) --------+  (carries anchor's 3 timestamps)
  |
  +- compute ToF -> distance -> output $DIST
```

## LED Indicators

| LED | Tag | Anchor |
|-----|------|------|
| LED601 (red) | MCU power -- always on | MCU power -- always on |
| LED602 (green) | Running -- 500 ms heartbeat | Running -- 1 s heartbeat |
| LED603 (green) | UWB comm -- flash on range success | UWB comm -- flash on response |
| LED604 (green) | Ranging status -- flash on 4-anchor cycle complete | Ranging status -- flash on request received |
| LED605 (red) | UWB power -- always on | UWB power -- always on |

## Qorvo Driver Integration

The real DW3000 driver is from the third-party distribution at
[br101/dw3000-decadriver-source](https://github.com/br101/dw3000-decadriver-source),
version v08.02.02 (dwt_uwb_driver from DW3_QM33_SDK_1.0.2.zip).

Files: `deca_device_api.h`, `deca_types.h`, `deca_interface.h`,
`deca_interface.c`, `deca_rsl.c`, `deca_compat.c`, `dw3000_device.c`,
`dw3000_deca_regs.h`, `dw3000_deca_vals.h`, `qmath.c`, `qmath.h`.

### Build modes

| Mode | Command | Description |
|------|---------|-------------|
| Real tag | `make TAG=y` | Full Qorvo driver, full RF transmit/receive |
| Real anchor | `make ANCHOR=y` | Full Qorvo driver, full RF transmit/receive |
| Stub tag | `make TAG=y UWB_STUB_MODE=1` | No-op stubs, no RF hardware access |
| Stub anchor | `make ANCHOR=y UWB_STUB_MODE=1` | No-op stubs, no RF hardware access |
| Host tests | `make test` | Protocol unit tests compiled with gcc on host |

### Local adaptations

- `deca_platform.c/h`: STM32F103 SPI probe interface
- `deca_stub.c`: No-op stub for stub-mode builds
- Build integration: Makefile selects real vs stub at compile time via `UWB_STUB_MODE`
- Callback bridge: `uwb_radio.c` routes `dwt_isr()` callbacks to the TWR state machine
- Platform layer: `deca_port.c` provides SPI, sleep, reset, wakeup, mutex

### License

- ISC: `Drivers/UWB/dw3000_driver/LICENSE-ISC.txt` (Qorvo driver core)
- QORVO-2: `Drivers/UWB/dw3000_driver/LICENSES/LicenseRef-QORVO-2.txt` (additional Qorvo terms)

## Verification Steps

1. SWD flash + LED heartbeat
2. USART2 output Boot message
3. EEPROM read/write test
4. Read DWM3000 DEV_ID (0xDECA0302)
5. 1-on-1 ranging (tag + 1 anchor)
6. Timeout recovery test
7. Antenna delay calibration
8. 4-anchor round-robin
