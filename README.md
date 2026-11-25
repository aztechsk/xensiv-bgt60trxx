# AZTech BGT60TRxx Driver

Driver and data-path test module for Infineon XENSIV BGT60TRxx 60 GHz FMCW radar sensors.

The project contains the AZTech BGT60TRxx low-level driver, substantially reworked from the [original Infineon XENSIV BGT60TRxx driver](https://github.com/Infineon/sensor-xensiv-bgt60trxx), together with an AZTech FreeRTOS test module and platform adaptation for the BGT60UTR sensor. The driver provides sensor initialization, register configuration, frame control, FIFO access and reset functions. The test module continuously verifies the complete sensor-to-MCU SPI/FIFO data path using the sensor's built-in LFSR test-data generator.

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

AZTech BGT60TRxx low-level driver implementation.

The driver detects the connected device from the CHIP_ID register, applies generated register configurations, controls frame generation, manages the FIFO threshold, reads FIFO samples and provides software and hardware reset functions.

It also supports the sensor's internal LFSR data-test mode and provides the corresponding software test-sequence generator.

### `xensiv_bgt60trxx.h`

Public low-level driver interface.

Contains the device descriptor, supported-device definitions, status codes, reset types and public driver API.

### `xensiv_bgt60trxx_regs.h`

BGT60TRxx register addresses, register fields and bit-mask definitions.

### `xensiv_bgt60trxx_platform.h`

Platform-dependent interface required by the low-level driver.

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

During initialization it creates one SPI HAL device using the bus, chip select and timing selected in `board.h` and `sysconf.h`.
Mode 0, 8-bit transfers, standard MISO and held chip select are driver requirements. The task configures the IRQ input,
uses the board-configured reset output, and owns the FIFO interrupt semaphore. Initialization also registers the `bgts`
command and creates the test task.

The supplied radar configuration uses 128 samples per chirp, one chirp per frame, one RX antenna and one TX antenna.

The test state machine performs the following sequence:

1. hardware-reset the sensor
2. initialize the known UTR11 with `xensiv_bgt60trxx_init_utr11_from_reset()` and verify its identity
3. apply the generated register configuration
4. configure the FIFO interrupt threshold for one complete frame
5. configure the sensor interrupt input
6. enable the internal LFSR data-test mode
7. start frame generation
8. wait for a high-level FIFO interrupt with a finite timeout
9. read one frame from the FIFO
10. compare every sample with the expected LFSR test sequence
11. repeat the FIFO read and verification continuously

The interrupt handler disables the sensor interrupt and signals the test task. After the FIFO frame has been processed successfully, the interrupt is enabled again.

If sensor initialization, configuration, frame start, FIFO interrupt waiting, FIFO access or sample verification fails,
the state machine disables the IRQ, drains the semaphore, waits `BGT60UTR_RESET_STM_TMO_MS`, increments the reset counter
and restarts from the hardware-reset state.

The platform implementation in this file maps the low-level driver interface to the project SPI and GPIO HALs. FIFO data is received as packed 12-bit samples and unpacked into 16-bit values before verification.

The `bgts` command reports:

- number of FIFO reads that passed the LL checks (counted before LFSR comparison)
- number of sample verification errors
- number of state-machine resets

### `bgt60utr_xensiv_test.h`

Exports `init_bgt60utr_xensiv_test()`.

## Platform integration

The low-level driver is MCU-independent and accesses all platform-specific functionality through `xensiv_bgt60trxx_platform.h`.

For the supplied BGT60UTR test, these platform functions are implemented directly in `bgt60utr_xensiv_test.c` using the project SPI HAL, GPIO HAL, FreeRTOS timing and critical-error facilities.

Short SPI transfers (up to four bytes) use `SPI_HAL_POLL`. Longer transfers and FIFO reads use `SPI_HAL_DMA`.
FIFO reads pass the command and payload as two segments of one transfer, with CS held across both segments.
The HAL device is initialized once at startup; the SAM4S backend allocates its private descriptor at that point.
No HAL allocations are made during acquisition or recovery. The target provides the SPI/GPIO HAL implementations,
shared-bus arbitration where required, pinmux, idle-high CS, and an output reset pin.

Example board configuration (`board.h`, SAM4S board):

```c
#define BGT60UTR_SPI_BUS_ID 0
#define BGT60UTR_SPI_CSEL_NUM SPI_HAL_CSEL0
#define BGT60UTR_CS_CONT_ID 0
#define BGT60UTR_CS_PIN_ID (1U << 11)
#define BGT60UTR_RST_CONT_ID 1
#define BGT60UTR_RST_PIN_ID (1U << 10)
#define BGT60UTR_IRQ_CONT_ID 0
#define BGT60UTR_IRQ_PIN_ID (1U << 23)
```

Example system configuration (`sysconf.h`):

```c
#define BGT60UTR_TEST_MODE_OFF 0
#define BGT60UTR_BASE_TEST_MODE 1
#define BGT60UTR_XENSIV_TEST_MODE 2
#define BGT60UTR_SENSOR_MODE BGT60UTR_XENSIV_TEST_MODE
#define BGT60UTR_TASK_PRIO (tskIDLE_PRIORITY + 3)
#define BGT60UTR_TASK_STACK_SIZE (configMINIMAL_STACK_SIZE + 50)
#define BGT60UTR_SPI_SCK_HZ 16000000
#define BGT60UTR_SPI_DLY_BCT_NS 0
#define BGT60UTR_SPI_DLY_BCS_NS 15
#define BGT60UTR_RESET_STM_TMO_MS 1000U
#define BGT60UTR_FIFO_INTR_TMO_MS 100U
```

These are application definitions, not built-in defaults. With XENSIV Test mode selected, the two timeouts must be
positive, the requested SCK must be positive and below 25 MHz for standard MISO, and the requested CS-to-clock delay
must be at least 9 ns. GPIO pin IDs are bit masks, not pin numbers. The 100 ms IRQ timeout is suitable for the
supplied approximately 5 ms frame configuration; adjust it if the radar configuration changes.

## LL driver contracts

The descriptor and platform interface are caller-owned. Serialize complete API calls to the same sensor, including multi-transaction
operations and reset delays. The supplied port has a shared SPI buffer and is task-context only. A fatal platform assertion indicates
an invalid API argument or descriptor state; the assertion handler must not return on failure. The sensor FIFO capacity is in
24-bit words; transfer lengths and thresholds are in 12-bit samples (two per word). The supplied port has a 192-byte FIFO payload
buffer for the current 128-sample configuration; a valid LL length is not necessarily supported by the platform buffer.

### Reset and initialization

For a known UTR11 after HW/SW reset, use `xensiv_bgt60trxx_init_utr11_from_reset()` after the required reset delay. This API writes
SFCTL reset defaults with the requested MISO mode before reading CHIP_ID and SFCTL. The GSR0 received with CHIP_ID is checked for
error flags in addition to the MISO mode. SW reset recovery does not reject these flags here; its FSTAT postcheck is unchanged.
The legacy `xensiv_bgt60trxx_init()` reads SFCTL
before changing the MISO mode and requires a master that can receive the current mode. The new entry point must not be used on an
unidentified sensor. On the previously hardware-tested SAM4S SPI mode-0 port, reset-default HS MISO caused a one-bit receive shift at 16 MHz; the direct
SFCTL write with HS=0 restored correct readback. HS operation is not verified on this board.

UTR11 SW reset restores the selected MISO mode, then checks selected MAIN, CHIP_ID, STAT0 and FSTAT fields; FIFO and FSM resets check
the relevant subset. The reset polling limit counts attempts, not milliseconds. These checks verify expected state, not execution
of a reset when that state was already present. TR13C and UTR13D retain legacy MAIN reset-bit polling. A reset does not reapply the
previous configuration. HW reset and failed operations may leave the descriptor non-NULL but the hardware state unsuitable for
acquisition. Recover and reinitialize as appropriate. The FreeRTOS delay conversion must satisfy the minimum-delay contract.

### Configuration and FIFO readout

`config()` validates nonempty input and register addresses before SW reset. For UTR11 it also rejects MAIN command/broadcast bits
and FIFO prefix mode, checks GSR0 during programming and verifies selected MAIN/SFCTL R/W fields and CHIP_ID afterward. It does not
read back all programmed registers. Reserved bits are excluded from the UTR11 comparison. The other device types retain the legacy
write sequence. Raw register access does not validate device-specific register availability or check GSR0 error flags; the `_ex()`
variants expose the first received status byte for diagnostics. In particular, a successful transport is not proof of a successful
register write. The caller must ensure raw writes do not invalidate MISO mode, configuration or FIFO sample format.

The FIFO sample API requires disabled prefix mode, an available even number of samples and sufficient platform buffer capacity.
It uses unbounded bursts (NBURSTS=0). On UTR11, hardware testing of bounded mode at 16 MHz found 27 words successful, 28 words with
correct samples but BURST_ERR, and 29/64 words with only the first 28 words correct. The precise internal mechanism is unconfirmed;
bounded FIFO access was rejected rather than imposing an undocumented limit or fragmenting transfers.

GSR0 is checked both during the burst and during the subsequent CHIP_ID read. Error flags from the burst may appear only in the
following SPI transaction; persistent error flags are available through FSTAT. A final CHIP_ID check verifies the sensor type,
not the identity of a particular unit or the integrity of every sample. For UTR11, both GSR0 MISO mode bits must also match the
initialized MISO mode; a mismatch returns COM_ERROR. An error in the final command may only appear on a later
transaction. Neither check replaces a payload checksum. On error discard the returned samples and recover: the FIFO may have
already been consumed. `get_fifo_status()` masks FILL_STATUS; use device-specific raw FSTAT access for fill-count diagnostics.

The LFSR comparison begins with `XENSIV_BGT60TRXX_INITIAL_TEST_WORD` (0x0001) as the first expected sample and advances once per
matching sample. Enabling LFSR alone does not clear FIFO or verify the hardware seed. The test establishes the starting state by
resetting/configuring the sensor before enabling LFSR and starting frame generation.

### Verification scope

The LL changes have been exercised with host mocks and the UTR11 standard-MISO LFSR test on SAM4S. This is not hardware validation
of TR13C/UTR13D, high-speed MISO, reset during active measurement, all possible register configurations or the complete platform
and STM error paths. The current LL byte order assumes little-endian storage. Platform-specific buffer and timing contracts remain
part of the integration requirements.

## Usage

For the XENSIV data-path test, enable `BGT60UTR_XENSIV_TEST_MODE` through the project configuration and call:

`init_bgt60utr_xensiv_test()`

during application startup.

The test then runs continuously in its own FreeRTOS task.

Use the `bgts` command to display the current FIFO and state-machine test statistics.

## License

The four low-level driver files derived from the original Infineon driver (`xensiv_bgt60trxx.c`, `xensiv_bgt60trxx.h`,
`xensiv_bgt60trxx_regs.h` and `xensiv_bgt60trxx_platform.h`) retain the Apache License 2.0 and carry the SPDX identifier:

```text
SPDX-License-Identifier: Apache-2.0
```

See `LICENSE` for the complete license text.

The original copyright and attribution notices are retained. See the original repository linked above for upstream provenance.

## Copyright

AZTech low-level driver modifications:

Copyright (c) 2026 AZTech

Original Infineon driver:

Copyright 2022 Infineon Technologies AG

AZTech test and platform adaptation:

Copyright (c) 2025 AZTech
