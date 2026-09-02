# XENSIV BGT60TRxx Driver

Driver and data-path test module for Infineon XENSIV BGT60TRxx 60 GHz FMCW radar sensors.

The project contains the Infineon BGT60TRxx sensor driver together with an AZTech FreeRTOS test module and platform adaptation for the BGT60UTR sensor. The driver provides sensor initialization, register configuration, frame control, FIFO access and reset functions. The test module continuously verifies the complete sensor-to-MCU SPI/FIFO data path using the sensor's built-in LFSR test-data generator.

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
- FreeRTOS state-machine data-path test
- interrupt-driven FIFO readout
- continuous LFSR sample verification
- automatic test recovery after communication or data errors
- runtime test statistics through the `bgts` command

## Files

### `xensiv_bgt60trxx.c`

Infineon BGT60TRxx driver implementation.

The driver detects the connected device from the CHIP_ID register, applies generated register configurations, controls frame generation, manages the FIFO threshold, reads FIFO samples and provides software and hardware reset functions.

It also supports the sensor's internal LFSR data-test mode and provides the corresponding software test-sequence generator.

### `xensiv_bgt60trxx.h`

Public Infineon driver interface.

Contains the device descriptor, supported-device definitions, status codes, reset types and public driver API.

### `xensiv_bgt60trxx_regs.h`

BGT60TRxx register addresses, register fields and bit-mask definitions.

### `xensiv_bgt60trxx_platform.h`

Platform-dependent interface required by the Infineon driver.

The surrounding project must provide:

- reset-pin control
- SPI register transfer
- SPI FIFO burst read
- millisecond delay
- 32-bit byte-order reversal
- runtime assertion handling

### `bgt60utr_xensiv_test.c`

AZTech FreeRTOS state-machine test and platform adaptation for the BGT60UTR sensor.

The test is compiled when:

`BGT60UTR_SENSOR_MODE == BGT60UTR_XENSIV_TEST_MODE`

During initialization it configures SPI bus 0 for mode 0, 8-bit transfers, a 16 MHz clock and chip select 0. It also configures the sensor reset and interrupt pins, creates the FIFO interrupt semaphore, registers the `bgts` command and starts the test task.

The supplied radar configuration uses 128 samples per chirp, one chirp per frame, one RX antenna and one TX antenna.

The test state machine performs the following sequence:

1. hardware-reset the sensor
2. initialize and identify the device
3. apply the generated register configuration
4. configure the FIFO interrupt threshold for one complete frame
5. configure the sensor interrupt input
6. enable the internal LFSR data-test mode
7. start frame generation
8. wait for a FIFO interrupt
9. read one frame from the FIFO
10. compare every sample with the expected LFSR test sequence
11. repeat the FIFO read and verification continuously

The interrupt handler disables the sensor interrupt and signals the test task. After the FIFO frame has been processed successfully, the interrupt is enabled again.

If sensor initialization, configuration, FIFO access or sample verification fails, the state machine waits 5 seconds, increments the reset counter and restarts from the hardware-reset state.

The platform implementation in this file maps the Infineon interface to the project SPI and PIO drivers. FIFO data is received as packed 12-bit samples and unpacked into 16-bit values before verification.

The `bgts` command reports:

- number of FIFO reads
- number of sample verification errors
- number of state-machine resets

### `bgt60utr_xensiv_test.h`

Exports `init_bgt60utr_xensiv_test()`.

## Platform integration

The Infineon driver is MCU-independent and accesses all platform-specific functionality through `xensiv_bgt60trxx_platform.h`.

For the supplied BGT60UTR test, these platform functions are implemented directly in `bgt60utr_xensiv_test.c` using the project SPI, PIO, FreeRTOS timing and critical-error facilities.

Short SPI register transfers use the normal SPI path. Longer transfers and FIFO reads use the project DMA-capable SPI transfer path.

Board-specific definitions for chip select, reset and interrupt signals are expected to be provided by the surrounding project.

## Usage

For the XENSIV data-path test, enable `BGT60UTR_XENSIV_TEST_MODE` through the project configuration and call:

`init_bgt60utr_xensiv_test()`

during application startup.

The test then runs continuously in its own FreeRTOS task.

Use the `bgts` command to display the current FIFO and state-machine test statistics.

## License

The supplied Infineon driver source files are licensed under the Apache License 2.0 and carry the SPDX identifier:

```text
SPDX-License-Identifier: Apache-2.0
```

See `LICENSE` for the complete license text.

The original source-file copyright notices must be retained.

## Copyright

Infineon driver:

Copyright 2022 Infineon Technologies AG

AZTech test and platform adaptation:

Copyright (c) 2025 AZTech
