# DW3000 Driver Source

## Origin
- Repository: https://github.com/br101/dw3000-decadriver-source
- Description: Third-party distribution of Qorvo/Decawave DW3000 driver source code
- Upstream identifier: dwt_uwb_driver 08.02.02 (from DW3_QM33_SDK_1.0.2.zip)
- Commit: 83913ce2096aa4860f2f24f4ffe50a9109ba88b2
- Import date: 2026-07-21

## Files imported
- deca_device_api.h, deca_types.h, deca_interface.h, deca_version.h, deca_private.h, deca_rsl.h
- deca_interface.c, deca_rsl.c, deca_compat.c
- dw3000_device.c, dw3000_deca_regs.h, dw3000_deca_vals.h
- qmath.c, qmath.h (from lib/qmath/)

## Local adaptations
- deca_platform.c/h: STM32F103 SPI probe interface
- deca_stub.c: No-op stub for host testing and build verification
- Build integration: Makefile selects real vs stub at compile time
- Callback bridge: uwb_radio.c routes dwt_isr() callbacks to TWR state machine
- Platform layer: deca_port.c provides SPI, sleep, reset, wakeup, mutex

## License
- ISC: LICENSE-ISC.txt — applies to material from the br101 distribution where
  explicitly identified; copyright Bruno Randolf.
- QORVO-2: LICENSES/LicenseRef-QORVO-2.txt — applies to the imported Qorvo
  DW3000 driver source files.
