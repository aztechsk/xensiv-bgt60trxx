# XENSIV BGT60TRxx Driver

Driver for Infineon XENSIV BGT60TRxx 60 GHz FMCW radar sensors.

The driver provides the basic sensor interface used to initialize and identify the device, configure its register set, control frame generation, access the FIFO, perform resets, and use the built-in FIFO data test mode.

## Supported devices

- BGT60TR13C
- BGT60UTR13D
- BGT60UTR11

## Features

- sensor initialization and automatic device detection
- 24-bit register read/write access over SPI
- application of generated register configurations
- radar frame start/stop control
- FIFO threshold configuration
- FIFO status and sample readout
- software and hardware reset support
- high-speed SPI read mode
- FIFO LFSR test-data mode and test-sequence generator

## Files

- `xensiv_bgt60trxx.c` - driver implementation
- `xensiv_bgt60trxx.h` - public driver interface
- `xensiv_bgt60trxx_regs.h` - sensor register definitions
- `xensiv_bgt60trxx_platform.h` - platform-dependent interface

## Platform interface

The application must provide the platform-specific functions declared in
`xensiv_bgt60trxx_platform.h`:

- reset-pin control
- SPI register transfer
- SPI FIFO burst read
- millisecond delay
- 32-bit byte-order reversal
- runtime assertion handling

This keeps the sensor driver independent of the MCU and SPI implementation.

## License

The supplied Infineon source files are licensed under the Apache License 2.0
and carry the SPDX identifier:

```text
SPDX-License-Identifier: Apache-2.0
```

See `LICENSE` for the complete license text.

The original source-file copyright notices must be retained.

## Copyright

Copyright 2022 Infineon Technologies AG
