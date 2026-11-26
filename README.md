# AZTech BGT60TRxx Driver

Embedded C low-level (LL) driver for Infineon XENSIV BGT60TRxx 60 GHz FMCW radar
sensors, with a FreeRTOS FIFO/LFSR data-path test for the BGT60UTR11AIP.

The LL provides sensor initialization, register configuration, frame control,
reset, FIFO status and raw 12-bit sample readout. It is substantially reworked
from the [original Infineon driver](https://github.com/Infineon/sensor-xensiv-bgt60trxx).
The supplied test STM exercises the digital data path from the sensor FIFO
through SPI to MCU memory. It is not a radar measurement or signal-processing API.

## Device support and verification scope

**Hardware verification is limited to our BGT60UTR11AIP silicon:**
DIGITAL_ID = `0x07`, RF_ID = `0x0C` (observed CHIP_ID = `0x00070C`), on the
ATSAM4S8B board with FreeRTOS 10.2.0, a 64 MHz MCU clock and 16 MHz SPI in
mode 0 with standard MISO (`high_speed = false`).

The LL recognizes the following device IDs. Recognition is not hardware
qualification of a device or silicon revision.

| Device | DIGITAL_ID / RF_ID (hex) | FIFO capacity (24-bit words) | Hardware verification |
| --- | --- | ---: | --- |
| BGT60UTR11AIP (UTR11) | `07/0C` | 2048 | Verified on the above board in LFSR test mode |
| BGT60UTR11 | `07/07`, `07/09`, `08/0C` | 2048 | Not verified |
| BGT60TR13C | `03/03` | 8192 | Legacy LL support, not verified |
| BGT60UTR13D | `06/06`, `06/0B` | 8192 | Legacy LL support, not verified |

UTR11 identification uses DIGITAL_ID bits 15:8 and RF_ID bits 7:0 of the
version register at address `0x02` (CHIP_ID in the LL). Bits 23:16 are reserved.
The driver does not identify individual units through the eFuse ID registers.

The UTR11 LL and the test STM have also been exercised using host-side mocks.
High-speed MISO, other silicon revisions, other boards, general radar ADC
acquisition and arbitrary register configurations have not been qualified.
Hardware recovery paths have not been fully qualified. Hardware fault injection and final long-duration testing of
the current revision remain separate from the normal-operation verification.

## Files and dependencies

| File | Purpose |
| --- | --- |
| `src/xensiv_bgt60trxx.c` / `.h` | LL implementation and public API |
| `src/xensiv_bgt60trxx_regs.h` | Register addresses and field masks; use device-specific definitions |
| `src/xensiv_bgt60trxx_platform.h` | Required platform interface and diagnostics contract |
| `src/bgt60utr_xensiv_test.c` / `.h` | UTR11 FreeRTOS test STM and its platform implementation |
| `Makefile`, `xensiv-bgt60trxx.hzp` | Integration with the parent project's GNU and CrossWorks builds |

The LL itself uses standard C headers and the platform interface. The current
wire encoding requires little-endian `uint32_t` storage. The client must
provide the platform functions; there is no direct LL dependency on FreeRTOS
or a specific SPI peripheral.

The supplied test additionally requires FreeRTOS tasks, semaphores and timing,
the project SPI/GPIO HAL backends, `board.h`, `sysconf.h`, and the project's
common types, logging, fatal-error, CMDLN and utility facilities. The build
files are intended for the parent project, not a standalone firmware build.

## Client guide: choosing the integration

- **Use the LL directly** for application-specific radar acquisition. The client
  supplies a platform implementation, sensor configuration, buffers, acquisition
  scheduling, sample processing and recovery policy.
- **Use the supplied test STM** for board bring-up and SPI/FIFO integrity testing.
  Call its initialization once at startup. It owns the sensor and runs
  autonomously; its public interface does not deliver radar samples to clients.

The test's platform functions are defined in `bgt60utr_xensiv_test.c` only when
`BGT60UTR_SENSOR_MODE == BGT60UTR_XENSIV_TEST_MODE`. For a custom LL client,
link `xensiv_bgt60trxx.c` with exactly one platform implementation. Do not link
another implementation of those functions together with the enabled test.
If compiling the test source with the test disabled, both mode-selection
macros still need to be defined. Do not access the test-owned sensor from a
second task while the test is running.

## Client guide: using the low-level driver

The caller owns the device descriptor, platform interface object, configuration
array and receive buffers. Keep the interface and descriptor alive for the
entire period of use. Calls are synchronous. Serialize whole operations to a
sensor, including their SPI transactions and reset delays; serialize shared
platform buffers too. The supplied port is task-context only. It is not an ISR
API. See the public headers for the complete contracts.

### Initialize, configure and start a known UTR11

Initialize the board and your platform interface first. CSN must remain high
through the hardware reset sequence. The following example is for the verified
standard-MISO UTR11; `regs` is a sensor-specific generated register array and
`block_samples` is the number of 12-bit samples to acquire per FIFO read.
The client must allocate adequate buffers and configure the IRQ before enabling
it, and ensure that no acquisition is in progress when restarting this sequence.
All arguments must meet the API preconditions. For `lfsr_test = true`, select
ADC1 only if comparing every sample with the LFSR sequence.

```c
#include "xensiv_bgt60trxx.h"

int32_t radar_start(xensiv_bgt60trxx_t *dev, void *iface,
		    const uint32_t *regs, uint32_t reg_count,
		    uint32_t block_samples, bool lfsr_test)
{
	int32_t ret;

	/* Bootstrap the interface before the first LL hardware reset. */
	*dev = (xensiv_bgt60trxx_t) { .iface = iface };
	xensiv_bgt60trxx_hard_reset(dev);
	ret = xensiv_bgt60trxx_init_utr11_from_reset(dev, iface, false);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}
	ret = xensiv_bgt60trxx_config(dev, regs, reg_count);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}
	ret = xensiv_bgt60trxx_set_fifo_limit(dev, block_samples);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}
	ret = xensiv_bgt60trxx_enable_data_test_mode(dev, lfsr_test);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}
	return (xensiv_bgt60trxx_start_frame(dev, true));
}
```

`init_utr11_from_reset()` is for a sensor already known to be UTR11. It does
not perform a reset. It first writes SFCTL reset defaults with the requested
MISO mode, then verifies the device type, GSR0 and SFCTL. This is necessary on
our SAM4S port because reset-default high-speed MISO was not read correctly.
Do not use this API to discover an unknown device. The legacy `init()` reads
SFCTL before changing the mode and requires a master that can read the current
mode as well as the requested mode; it does not perform the same verification.

`config()` issues a SW reset before programming the register list. Each word
contains the register address in bits 31:25 and the 24-bit data in bits 23:0;
bit 24 is ignored by the configuration API. Use a nonempty, device-specific
configuration (e.g. from the radar configurator). On UTR11, the list is checked
before reset: addresses `0x02`, `0x03`, `0x58`, `0x5D`, `0x5E`, and
`0x61..0x7F` are rejected; MAIN command/broadcast bits and SFCTL prefix mode
must be zero, and FIFO_PD_MODE must not be 3. This is not a complete register
map or configuration validator. When present, the SFCTL word has its threshold
cleared and MISO mode set by the LL; set the desired threshold after config.
UTR11 programming checks GSR0 and verifies selected MAIN/SFCTL fields and
CHIP_ID, not every register. `start_frame(true)` checks command transport,
not that the FSM actually started.

### Read samples and stop acquisition

`get_fifo_size()` returns a capacity in **24-bit words**, while
`set_fifo_limit()` and `get_fifo_data()` take a count of **12-bit samples**.
On UTR11, 2048 FIFO words hold 4096 samples. A count must be positive, even and
within both the sensor capacity and the platform transfer limit. A FIFO block
need not be a radar frame: the client defines the block size and interprets the
channel/chirp/frame ordering from the active radar configuration. Prefix
headers are not supported by the sample API.

Set the FIFO threshold in samples (`FIFO_CREF = block_samples / 2 - 1`).
Use the FIFO IRQ or other appropriate availability mechanism to ensure a whole
block is ready before reading. Qualify IRQ threshold behavior for new silicon
and configurations. IRQ is a FIFO-level indication, not a frame
counter; it can be low while CSN is low. Use a finite wait timeout and avoid
relying on a single rising edge when rearming the interrupt. Do not use raw
FSTAT.FILL_STATUS as a stable live count while the ADC is filling the FIFO.

```c
/* After the client has established that block_samples are available. */
ret = xensiv_bgt60trxx_get_fifo_data(dev, samples, block_samples);
if (ret == XENSIV_BGT60TRXX_STATUS_OK) {
	/* Process block_samples uint16_t elements, each containing 12 bits. */
} else {
	/* Discard the block and recover the sensor before continuing. */
}
```

The FIFO read uses an unbounded SPI burst (`NBURSTS = 0`) followed by a CHIP_ID
read. The LL checks GSR0 from both transfers, the detected device type and (on
UTR11) both MISO-mode indications. A successful return does not guarantee that
all payload bits are correct: there is no payload checksum, and errors in the
last command can be reported by a later transaction. Do not retry a failed
read as if the FIFO pointer were unchanged.

To stop acquisition, disable the client's FIFO interrupt/wait mechanism and
call `xensiv_bgt60trxx_start_frame(dev, false)` (FSM reset). Check the return
status. To start a fresh data stream, establish a known FIFO and sensor state;
use the reset/configuration sequence above when needed. An FSM reset alone
is not a FIFO reset. SW reset does not reapply a radar configuration.

### Status, diagnostics and recovery

| LL status (prefix `XENSIV_BGT60TRXX_STATUS_`) | Meaning |
| --- | --- |
| `OK` | Operation completed according to its documented checks |
| `COM_ERROR` | SPI transport or register/MISO verification failure |
| `DEV_ERROR` | Unsupported or unexpected device type |
| `TIMEOUT_ERROR` | Soft-reset completion conditions were not met within the polling limit |
| `GSR0_ERROR` | Rejected sensor GSR0 error flags during an LL validation |

Invalid arguments and descriptor states are fatal platform assertions, not
recoverable LL statuses. Treat non-OK operational returns as failures of the
current operation; the sensor or FIFO may already have changed. Recover by
resetting, reinitializing and restoring the configuration before normal use.
The LL does not automatically recover or invalidate the descriptor after all
failures. It does not repair a failed MCU SPI controller or bus lock.

SW, FIFO and FSM resets have different effects. UTR11 SW reset also restores
and verifies the requested MISO mode; reset polling checks selected expected
register states, not execution of the reset command if those states were already
present. The default `XENSIV_BGT60TRXX_RESET_WAIT_TIMEOUT` is 10 polling attempts,
not milliseconds. An override must be a preprocessor integer expression in the
range `0..UINT32_MAX`. Keep it positive for normal operation; zero issues the
reset but skips polling and MISO restoration and returns `TIMEOUT_ERROR` unless
an earlier transport error occurs. The LL requests 1 ms delays after
the reset command and between unsuccessful attempts, and 10 ms after successful
verification. Each attempt may include multiple SPI transfers.

Raw `get_reg()` and `set_reg()` access addresses `0x00..0x7E` and return
transport status only. Their `_ex()` variants optionally return the first
received GSR0 byte, including reserved bits. Raw access does not validate
register availability or access permissions; address and data choices remain
the client's responsibility. Raw writes can invalidate descriptor assumptions.
`get_fifo_status()` returns FSTAT with its fill-count bits cleared. Use raw
access to the device-specific FSTAT address for fill-count diagnostics when the
FSM is held. GSR0 error flags can describe a preceding command; FSTAT provides
persistent error flags. See the public header for operation-specific checks.

### Implement the platform interface

See `xensiv_bgt60trxx_platform.h` for the exact signatures. The port must supply:

| Function (prefix `xensiv_bgt60trxx_platform_`) | Contract |
| --- | --- |
| `rst_set` | Drive RST high/low; board keeps CSN high during reset |
| `spi_transfer` | Synchronous full-duplex transfer, bytes in wire order, CSN held throughout; support NULL TX or RX (not both) |
| `spi_fifo_read` | Four-byte burst header followed by packed sample payload under one CSN assertion; return GSR0 low nibble and unpack samples |
| `delay` | At least the requested nonzero duration in ms, including tick phase |
| `word_reverse` | Unconditional 32-bit byte swap |
| `assert` | On false, a fatal error handler that does not return, including release builds |
| `diag` | Report the first LL validation failure or reset polling timeout; a no-op is permitted |

SPI functions return LL `OK` or `COM_ERROR`. Complete or stop hardware access
to caller buffers before returning, including on failure. The diagnostic hook
must not access the sensor or change the operation's status. Capture any native
SPI error code at the transport boundary if it is useful to the application.

For the verified UTR11 port use SPI mode 0, 8-bit transfers, MSB first and a
clock below 25 MHz for standard MISO. Ensure actual SPI setup/hold timing, CSN
lead time (at least 9 ns), tail time, voltage levels and reset timing satisfy
the board and sensor requirements. During HW reset keep CSN high for at least
100 ns before, during and for at least 100 ns after the active-low RST pulse;
the pulse itself must be at least 100 ns. The LL requests 1 ms at each step,
and the test uses 2 ms. High-speed MISO changes the slave data-launch edge;
a lower clock alone does not guarantee a compatible master read mode.

FIFO transfers use two samples per three payload bytes: the first sample is
bits 23:12 of the 24-bit word, the second bits 11:0. Transmit dummy `0xFF`
bytes during the payload and store each result in a separate `uint16_t`.
For UTR11 the burst command targets FIFO address `0x64`; preserve the received
GSR0 bits 3:0 in the numeric `*fifo_cmd`. The current little-endian port receives
all four header bytes in place. Bounded bursts are intentionally not used
because they failed in hardware tests on our UTR11 silicon.

## Client guide: using the FreeRTOS LFSR test

### Board and system configuration

Example `board.h` definitions for the verified SAM4S board (controller IDs are
GPIO controller indices; pin IDs are bit masks):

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

The board provides SPI pinmux, idle-high CSN and a configured RST output. The
STM configures the IRQ input with pull-down, Schmitt trigger, no input filter
and high-level interrupt. Enable the SPI/GPIO HAL backends and provide shared
SPI bus arbitration where needed. The PIO interrupt priority must permit
FreeRTOS FromISR API calls.

Example `sysconf.h` definitions:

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

These are application settings, not module defaults. Stack size is in
`StackType_t` units; verify the actual high-water mark for your build and
recovery paths. The task priority and bus sharing must allow timely servicing
of the FIFO. The two timeouts must be positive, the requested SCK positive and
below 25 MHz, and the requested CS-to-clock delay at least 9 ns. The target's
`ms_to_os_ticks()` must satisfy the minimum-delay contract. The example IRQ
wait timeout is suitable for the supplied configuration, not every chirp setup.

### Start the test

After board, HAL and system-service initialization, call once at startup:

```c
#include "bgt60utr_xensiv_test.h"

/* In application startup, with XENSIV Test mode selected. */
init_bgt60utr_xensiv_test();
```

The function creates a system-lifetime SPI HAL device, binary semaphore and
acquisition task, and registers `bgts`. It returns without waiting for sensor
initialization or the first frame. Startup allocation failures are fatal.

The generated configuration in `bgt60utr_xensiv_test.c` uses 128 samples per
chirp, one chirp per frame, one RX (ADC1), one TX, and a frame repetition time
of approximately 5.00949 ms. One FIFO read transfers 192 payload bytes into a
128-element sample array. The platform uses polling for four-byte register
transfers and DMA for the burst (header plus payload under one CSN assertion).
There are no new allocations during acquisition or sensor recovery.

For LFSR testing, use ADC1 only. The LFSR is seeded by FSM reset and must be
enabled with an empty FIFO. The test establishes this state via HW reset and
`config()` (SW reset includes FIFO and FSM resets), then enables LFSR and
starts frames. The first expected value is `0x0001`; advance the software
reference once per matching sample, continuously across FIFO blocks. The
4095-state sequence is periodic and cannot detect every possible data loss.
It verifies the digital data path, not RF or analog measurement performance.

When changing the configuration, regenerate the register array and metadata
together. Compile-time checks require the generated register count to match
`register_list[]`, exactly one RX, positive chirp/sample counts, and an even
frame sample count no greater than 4096. They do not verify ADC selection or
sample counts encoded in the registers. The SPI buffer is sized from the frame
sample count with a minimum of four bytes for register transfers. Adapt the IRQ
timeout and scheduling to the new configuration; qualify it on hardware.

The ISR disables the sensor IRQ and gives a binary semaphore. The task reads
one block, checks every sample, and rearms the high-level IRQ. On a communication
error, interrupt timeout or sample mismatch, the STM disables IRQ, drains the
semaphore, waits the configured recovery delay and restarts at HW reset.
It reuses its startup resources and retries indefinitely if the fault persists.

### Diagnostics (`bgts`)

Example output during normal operation:

```text
BGT60UTR cnt: fifo_read=1100 smpl_err=0
BGT60UTR cnt: stm_rst=0 wait_int_tmo=0
BGT60UTR STM err: init=0 cfg=0 fifo_limit=0
BGT60UTR STM err: test_mode=0 start=0 fifo=0
BGT60UTR SPI err: spi=0 spi_ret=0
BGT60UTR LL err: chip_id=0 miso_mode=0 readback=0
BGT60UTR LL err: soft_rst_tmo=0
BGT60UTR GSR0 err: total=0 clk=0 burst=0 fou=0 last=0x00
```

| Field | Meaning |
| --- | --- |
| `fifo_read` | FIFO blocks passing LL checks, before LFSR comparison |
| `smpl_err` | Blocks with an LFSR mismatch; checking stops at the first mismatch |
| `stm_rst` | Recovery cycles counted after the delay, before the next HW reset |
| `wait_int_tmo` | FIFO interrupt wait timeouts |
| `init`, `cfg`, `fifo_limit` | Failed LL init, config and FIFO threshold operations |
| `test_mode`, `start`, `fifo` | Failed LL test-mode, frame-start and FIFO-read operations |
| `spi`, `spi_ret` | Failed HAL transfers and last nonzero native SPI HAL return code |
| `chip_id`, `miso_mode`, `readback` | Unexpected sensor type, MISO mode or register verification failure |
| `soft_rst_tmo` | Exhausted polling for SW, FSM or FIFO reset |
| `total`, `clk`, `burst`, `fou`, `last` | Rejected GSR0 responses, clock/burst/FIFO error flags, last rejected GSR0 byte |

If `smpl_err` is nonzero, `bgts` also prints the last mismatch's zero-based frame
and sample indices, expected (`exp`) and received (`got`) values. The frame
index starts again at zero after each acquisition restart. Counters accumulate
from MCU startup, survive sensor recovery and wrap naturally. More than one
GSR0 flag can be set in a response, so flag counters need not sum to `total`.
STM, SPI and LL counters can describe the same failure; do not add them to
calculate a total error count. LL diagnostics do not count raw access errors
or status flags deliberately ignored by the reset path.

The command takes a short synchronized snapshot and logs it outside the critical
section at raised terminal task priority, restoring priority afterward. A
snapshot can show an operation or recovery in progress. A normal successful
acquisition has no additional diagnostic calls or sensor transactions.

## References

- Infineon BGT60UTR11AIP datasheet V1.4, 2026-11-11: sections 4.5 (version ID),
  4.9 (SFCTL), 4.48/4.49 (FSTAT/GSR0), 5.2/5.3 (FIFO/SPI), 5.4/5.5 (resets),
  10.2 (LFSR) and 10.4 (IRQ).
- Public API documentation in `xensiv_bgt60trxx.h`,
  `xensiv_bgt60trxx_platform.h` and `bgt60utr_xensiv_test.h`.

## License

The four LL driver files derived from the original Infineon driver
(`xensiv_bgt60trxx.c`, `xensiv_bgt60trxx.h`, `xensiv_bgt60trxx_regs.h` and
`xensiv_bgt60trxx_platform.h`) retain the Apache License 2.0 and the SPDX
identifier `Apache-2.0`. See `LICENSE` for the complete license text.
The original copyright and attribution notices are retained.

AZTech low-level driver modifications: Copyright (c) 2026 AZTech.
Original Infineon driver: Copyright 2022 Infineon Technologies AG.
AZTech test and platform adaptation: Copyright (c) 2025 AZTech.
