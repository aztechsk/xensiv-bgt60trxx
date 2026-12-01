/**
 * xensiv_bgt60trxx.h
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 *
 * AZTech driver, substantially reworked from Infineon's original
 * XENSIV BGT60TRxx driver.
 *
 * Copyright 2022 Infineon Technologies AG (original work).
 * SPDX-License-Identifier: Apache-2.0
 * See LICENSE.
 */

#ifndef XENSIV_BGT60TRXX_H
#define XENSIV_BGT60TRXX_H

/**
 * @file xensiv_bgt60trxx.h
 * @brief Low-level driver for XENSIV BGT60TRxx 60 GHz FMCW radar sensors.
 *
 * Hardware verification is limited to BGT60UTR11AIP DIGITAL_ID=0x07,
 * RF_ID=0x0c on the SAM4S standard-MISO port in LFSR test mode.
 * Other recognized devices/revisions and high-speed MISO are not
 * hardware-qualified. See README.md for the verification scope.
 *
 * The caller owns the device descriptor and platform interface object. Both
 * must remain valid while the device is in use. Platform operations are
 * declared in xensiv_bgt60trxx_platform.h.
 *
 * Calls are synchronous. The driver does not serialize access to a device;
 * the caller must serialize entire API calls, including all transactions
 * and delays in a call. Shared platform resources also require serialization.
 * The supplied FreeRTOS port is intended for task context. The current LL
 * wire encoding requires little-endian uint32_t storage; see the platform header.
 * Except for initialization, raw register access, hard reset and the LFSR
 * utility, operations require a successfully initialized descriptor with a
 * valid interface and detected type. Raw register access and hard reset
 * require a valid interface but do not require a detected type. A NULL
 * descriptor, required interface or required type is a programming error
 * and triggers a fatal platform assertion. The caller must ensure that all
 * non-NULL pointers refer to valid objects; the driver cannot verify their
 * lifetime or whether a reset has invalidated the sensor configuration.
 * Raw writes can change the actual MISO mode, reset or broadcast state, or
 * FIFO format without updating the descriptor. The caller must restore
 * compatible communication and configuration before using dependent APIs.
 * The register access APIs enforce the address range 0x00..0x7e, excluding
 * the burst command address 0x7f. They do not validate device-specific
 * register availability or access permissions.
 */

#include <stdint.h>
#include <stdbool.h>
#include "xensiv_bgt60trxx_regs.h"

/** Operation completed according to its documented checks, not a general hardware acknowledgement. */
#define XENSIV_BGT60TRXX_STATUS_OK (0)
/** SPI communication error or failed register/MISO-mode verification. */
#define XENSIV_BGT60TRXX_STATUS_COM_ERROR (1)
/** Unsupported or unexpected device type. */
#define XENSIV_BGT60TRXX_STATUS_DEV_ERROR (2)
/** Software reset completion condition not met within the polling limit. */
#define XENSIV_BGT60TRXX_STATUS_TIMEOUT_ERROR (3)
/** Rejected GSR0 error flags during FIFO read or UTR11 validation (init, config or SFCTL update). */
#define XENSIV_BGT60TRXX_STATUS_GSR0_ERROR (4)
/** Initial LFSR state. */
#define XENSIV_BGT60TRXX_INITIAL_TEST_WORD (0x0001U)
/** Number of 12-bit samples per 24-bit FIFO word. */
#define XENSIV_BGT60TRXX_NUM_SAMPLES_FIFO_WORD (2U)
#define XENSIV_BGT60TRXX_FIFO_WORD_SIZE_BYTES (3U)
#define XENSIV_BGT60TRXX_SPI_BURST_HEADER_SIZE_BYTES (4U)
/** Maximum number of reset polling attempts, not milliseconds.
 * Override with a preprocessor integer expression in the range 0..UINT32_MAX.
 * Zero issues the reset but skips polling.
 */
#ifndef XENSIV_BGT60TRXX_RESET_WAIT_TIMEOUT
#define XENSIV_BGT60TRXX_RESET_WAIT_TIMEOUT (10U)
#endif
#if (XENSIV_BGT60TRXX_RESET_WAIT_TIMEOUT) < 0 || (XENSIV_BGT60TRXX_RESET_WAIT_TIMEOUT) > UINT32_MAX
#error "XENSIV_BGT60TRXX_RESET_WAIT_TIMEOUT must be in the range 0..UINT32_MAX"
#endif

/** @brief Software-triggered reset commands; select exactly one, not a bitmask. */
typedef enum {
	/** Software reset: restores register defaults, resets counters, FIFO and FSM. */
	XENSIV_BGT60TRXX_RESET_SW = 0x1 << XENSIV_BGT60TRXX_REG_MAIN_RESET_POS,
	/** FSM reset: enters deep sleep and resets FSM counters and timers. */
	XENSIV_BGT60TRXX_RESET_FSM = 0x2 << XENSIV_BGT60TRXX_REG_MAIN_RESET_POS,
	/** FIFO reset: resets FIFO pointers and implicitly resets the FSM. */
	XENSIV_BGT60TRXX_RESET_FIFO = 0x4 << XENSIV_BGT60TRXX_REG_MAIN_RESET_POS
} xensiv_bgt60trxx_reset_t;

/** @brief Recognized sensor types; recognition does not imply hardware qualification. */
typedef enum {
	XENSIV_DEVICE_BGT60TR13C = 0,
	XENSIV_DEVICE_BGT60UTR13D = 1,
	XENSIV_DEVICE_BGT60UTR11 = 2,
	XENSIV_DEVICE_UNKNOWN = -1
} xensiv_bgt60trxx_device_t;

struct xensiv_bgt60trxx_type;

/**
 * @brief Caller-owned device descriptor. Its members are driver-private state.
 *
 * To perform hard_reset() before initialization, the caller may bootstrap
 * a zero-initialized descriptor by setting iface to a valid platform interface.
 * init() or init_utr11_from_reset() must follow before typed operations.
 */
typedef struct {
	void *iface; /**< Platform interface. */
	const struct xensiv_bgt60trxx_type *type; /**< Detected device type. */
	bool high_speed; /**< High-speed MISO mode. */
} xensiv_bgt60trxx_t;

/**
 * @brief Initialize the device descriptor, set the MISO mode and identify the sensor.
 *
 * This function does not reset the sensor. The caller must establish a known
 * sensor state before initialization. The SPI timing must support both the
 * current and requested MISO modes: SFCTL is read before its MISO_HS_READ
 * bit is changed. Use a clock below 25 MHz if the current mode is unknown,
 * subject to the SPI timing requirements. A low clock alone does not ensure
 * correct readback in both modes. For a known UTR11 after reset on a master
 * that cannot read reset-default HS MISO, use init_utr11_from_reset instead.
 * All other SFCTL bits are preserved in the write value. No SFCTL readback
 * or GSR0 error check is performed by this legacy initialization API.
 * The previous device type is invalidated at entry; on failure the
 * descriptor is not initialized (dev->type is NULL).
 *
 * @param[out] dev Caller-allocated device descriptor.
 * @param[in] iface Platform interface object.
 * @param[in] high_speed Enable high-speed MISO (data changes on the rising SPI clock edge).
 * @return XENSIV_BGT60TRXX_STATUS_OK, XENSIV_BGT60TRXX_STATUS_COM_ERROR or
 * XENSIV_BGT60TRXX_STATUS_DEV_ERROR.
 */
int32_t xensiv_bgt60trxx_init(xensiv_bgt60trxx_t *dev, void *iface, bool high_speed);

/**
 * @brief Initialize a known BGT60UTR11 after a hardware or software reset.
 *
 * Writes the documented UTR11 SFCTL reset value with the requested MISO
 * mode before any register read. Verifies CHIP_ID, the MISO mode and error
 * bits of GSR0 received with CHIP_ID, and the documented R/W fields of SFCTL;
 * reserved bits are ignored in comparison. GSR0 reports preceding transactions;
 * the final SFCTL read does not check GSR0.
 * Unlike init(), this overwrites SFCTL with reset defaults. No reset is
 * performed by this function. The device type must be known by the caller
 * before the write; never use this entry point for an unidentified sensor.
 *
 * @pre UTR11 has been reset, the required reset delay has elapsed and
 *      the master can transmit a register write in the reset-default mode
 *      and receive data in the requested MISO mode (standard: SCK < 25 MHz).
 * @param[out] dev Caller-allocated device descriptor; type is NULL on failure.
 * @param[in] iface Platform interface object.
 * @param[in] high_speed Enable high-speed MISO.
 * @return XENSIV_BGT60TRXX_STATUS_OK, XENSIV_BGT60TRXX_STATUS_COM_ERROR
 * (SPI or MISO/SFCTL verification failure) or XENSIV_BGT60TRXX_STATUS_DEV_ERROR
 * (CHIP_ID does not identify a UTR11), or XENSIV_BGT60TRXX_STATUS_GSR0_ERROR
 * (error flags in GSR0 received with CHIP_ID).
 */
int32_t xensiv_bgt60trxx_init_utr11_from_reset(xensiv_bgt60trxx_t *dev, void *iface, bool high_speed);

/**
 * @brief Get the detected sensor type.
 *
 * @param[in] dev Successfully initialized device descriptor.
 * @return Detected device type.
 */
xensiv_bgt60trxx_device_t xensiv_bgt60trxx_get_device(const xensiv_bgt60trxx_t *dev);

/**
 * @brief Perform a software reset and apply the register configuration.
 *
 * Each configuration word contains the SPI register address in bits 31:25
 * and register data in bits 23:0; bit 24 is ignored. Addresses must be in 0x00..0x7e;
 * 0x7f is reserved for the burst command. An invalid address triggers a
 * platform assertion before the SW reset; len must be nonzero.
 * The configuration can be generated by the BGT60TRxx configurator.
 * When writing SFCTL, the driver clears FIFO_CREF and sets MISO_HS_READ
 * according to the device descriptor. On UTR11, SW reset restores and
 * verifies the selected MISO mode even if regs contains no SFCTL word.
 * On UTR11, the entire list is also checked before reset. Writes to CHIP_ID,
 * STAT1, EFUSE1, CHIP_ID0, CHIP_ID1 and addresses 0x61..0x7e are rejected.
 * MAIN command bits, SPI broadcast mode and SFCTL PREFIX_EN must be zero;
 * the reserved SFCTL FIFO_PD_MODE value 3 is rejected. These violations
 * trigger a platform assertion. Other undocumented addresses are not
 * rejected solely because they are absent from the register map.
 * GSR0 error flags and the MISO mode are checked during each configuration
 * write and the final reads of MAIN, SFCTL and CHIP_ID. MAIN and SFCTL
 * documented R/W bits must match
 * the last effective write (or reset defaults if omitted). Reserved bits
 * are excluded from comparison, not changed in the supplied words.
 * GSR0 reports preceding transactions, not confirmation of the current
 * command. These checks do not verify every programmed register. TR13C
 * and UTR13D retain their original configuration write sequence.
 * After any operational failure the configuration may be incomplete;
 * reset and reinitialize before acquisition.
 *
 * @param[in] dev Successfully initialized device descriptor.
 * @param[in] regs Configuration word array, stable throughout the call.
 * @param[in] len Positive number of 32-bit words in regs.
 * @return XENSIV_BGT60TRXX_STATUS_OK, XENSIV_BGT60TRXX_STATUS_COM_ERROR,
 * XENSIV_BGT60TRXX_STATUS_TIMEOUT_ERROR, XENSIV_BGT60TRXX_STATUS_DEV_ERROR
 * (unexpected CHIP_ID) or XENSIV_BGT60TRXX_STATUS_GSR0_ERROR (UTR11 configuration).
 */
int32_t xensiv_bgt60trxx_config(xensiv_bgt60trxx_t *dev, const uint32_t *regs, uint32_t len);

/**
 * @brief Write a 24-bit sensor register.
 *
 * The received GSR0 byte is discarded.
 *
 * @param[in] dev Device descriptor with a valid interface; type may be NULL.
 * @param[in] reg_addr Register address (0x00..0x7e); other values trigger a platform assertion.
 * @param[in] data Register value (low 24 bits).
 * @return XENSIV_BGT60TRXX_STATUS_OK on transport success (not write verification),
 * or XENSIV_BGT60TRXX_STATUS_COM_ERROR.
 */
int32_t xensiv_bgt60trxx_set_reg(const xensiv_bgt60trxx_t *dev, uint32_t reg_addr, uint32_t data);

/**
 * @brief Write a 24-bit sensor register and optionally return GSR0.
 *
 * The returned GSR0 is the first received SPI byte, including reserved bits.
 * It can report errors from earlier transactions; it does not confirm this write.
 * GSR0 error bits do not affect the return code, allowing diagnostic and reset
 * operations even when the sensor reports errors.
 *
 * @param[in] dev Device descriptor with a valid interface; type may be NULL.
 * @param[in] reg_addr Register address (0x00..0x7e); other values trigger a platform assertion.
 * @param[in] data Register value (low 24 bits).
 * @param[out] gsr0 Received GSR0 byte, or NULL to discard it. Not modified on SPI failure.
 *                  Must not overlap the device descriptor.
 * @return XENSIV_BGT60TRXX_STATUS_OK or XENSIV_BGT60TRXX_STATUS_COM_ERROR.
 */
int32_t xensiv_bgt60trxx_set_reg_ex(const xensiv_bgt60trxx_t *dev, uint32_t reg_addr, uint32_t data, uint8_t *gsr0);

/**
 * @brief Read a 24-bit sensor register.
 *
 * The received GSR0 byte is discarded.
 *
 * @param[in] dev Device descriptor with a valid interface; type may be NULL.
 * @param[in] reg_addr Register address (0x00..0x7e); other values trigger a platform assertion.
 * @param[out] data Non-NULL register value (low 24 bits), valid on success only;
 * may be modified by a failed platform transfer. Must not overlap the descriptor.
 * @return XENSIV_BGT60TRXX_STATUS_OK or XENSIV_BGT60TRXX_STATUS_COM_ERROR.
 */
int32_t xensiv_bgt60trxx_get_reg(const xensiv_bgt60trxx_t *dev, uint32_t reg_addr, uint32_t *data);

/**
 * @brief Read a 24-bit sensor register and optionally return GSR0.
 *
 * The returned GSR0 is the first received SPI byte, including reserved bits.
 * It can report errors from earlier transactions; it does not confirm this read.
 * GSR0 error bits do not affect the return code, allowing diagnostic and reset
 * operations even when the sensor reports errors.
 *
 * @param[in] dev Device descriptor with a valid interface; type may be NULL.
 * @param[in] reg_addr Register address (0x00..0x7e); other values trigger a platform assertion.
 * @param[out] data Non-NULL register value (low 24 bits), valid on success only;
 * may be modified by a failed platform transfer. Must not overlap the descriptor.
 * @param[out] gsr0 Received GSR0 byte, or NULL to discard it. Not modified on SPI failure.
 *                  Must not overlap data or the device descriptor.
 * @return XENSIV_BGT60TRXX_STATUS_OK or XENSIV_BGT60TRXX_STATUS_COM_ERROR.
 */
int32_t xensiv_bgt60trxx_get_reg_ex(const xensiv_bgt60trxx_t *dev, uint32_t reg_addr, uint32_t *data, uint8_t *gsr0);

/**
 * @brief Get the FIFO capacity.
 *
 * @param[in] dev Successfully initialized device descriptor.
 * @return Capacity in 24-bit FIFO words (two 12-bit samples per word).
 */
uint16_t xensiv_bgt60trxx_get_fifo_size(const xensiv_bgt60trxx_t *dev);

/**
 * @brief Read FIFO status and error flags.
 *
 * The underlying raw register read checks transport only, not GSR0.
 *
 * @param[in] dev Successfully initialized device descriptor.
 * @param[out] status FIFO status with the fill-level bits cleared, valid on
 * success only; may be modified on failure. Use the FSTAT masks in
 * xensiv_bgt60trxx_regs.h. For raw FILL_STATUS diagnostics use get_reg()
 * with the device-specific FSTAT address. On UTR11 the fill count is
 * not reliable while the ADC is filling the FIFO.
 * @return XENSIV_BGT60TRXX_STATUS_OK or XENSIV_BGT60TRXX_STATUS_COM_ERROR.
 */
int32_t xensiv_bgt60trxx_get_fifo_status(const xensiv_bgt60trxx_t *dev, uint32_t *status);

/**
 * @brief Set the FIFO interrupt threshold.
 *
 * On UTR11, check GSR0 and the selected MISO mode during the read-modify-write
 * and verify FIFO_CREF in a subsequent SFCTL read. Other SFCTL fields are
 * preserved in the write value but are not verified. On TR13C and UTR13D,
 * check SPI transport only (no readback). On error, the sensor state may
 * already have changed; recover before continuing acquisition.
 *
 * @param[in] dev Successfully initialized device descriptor.
 * @param[in] num_samples Threshold in 12-bit samples; positive, even and
 * no greater than twice the FIFO word capacity. FIFO_CREF is set to
 * (num_samples / XENSIV_BGT60TRXX_NUM_SAMPLES_FIFO_WORD) - 1.
 * This sets a hardware threshold, not the platform transfer capacity.
 * @return XENSIV_BGT60TRXX_STATUS_OK, XENSIV_BGT60TRXX_STATUS_COM_ERROR
 * (including UTR11 MISO or readback mismatch), or
 * XENSIV_BGT60TRXX_STATUS_GSR0_ERROR (UTR11).
 */
int32_t xensiv_bgt60trxx_set_fifo_limit(const xensiv_bgt60trxx_t *dev, uint32_t num_samples);

/**
 * @brief Read samples from the FIFO using an SPI burst transfer.
 *
 * Uses unbounded FIFO burst mode (NBURSTS=0). Bounded FIFO bursts were
 * rejected after UTR11 hardware tests showed burst errors at 28 words
 * and invalid data beyond that boundary.
 * Checks GSR0 of the burst and, if successful, of a subsequent CHIP_ID read
 * to detect errors reported by the sensor after the burst. If both transfers
 * succeed without GSR0 errors, the CHIP_ID must identify the device type
 * detected during initialization. For UTR11, both received GSR0 MISO mode
 * bits must also match dev->high_speed; a mismatch returns COM_ERROR.
 * This checks the sensor type, not the identity of an individual sensor.
 * Neither transfer provides a payload checksum.
 * GSR0 reports errors from preceding transactions; an error in the final
 * CHIP_ID command itself may only be reported by a later transaction.
 * FIFO prefix headers must be disabled; the sample API does not parse them.
 * UTR11 config() rejects PREFIX_EN; for other types and direct register
 * writes, the caller must ensure the prefix is disabled. The caller must
 * arrange that enough FIFO samples are available and that the requested
 * length fits the platform buffer/transfer limits as well as the sensor FIFO.
 * Access to the same sensor must be serialized across both transactions.
 * On error the FIFO may already have been consumed; discard the samples
 * and recover the sensor state before resuming acquisition.
 *
 * @param[in] dev Successfully initialized device descriptor.
 * @param[out] data Buffer for at least num_samples uint16_t elements, one
 * 12-bit sample per element. Contents are valid on success only, may be
 * modified on failure, and must not overlap the descriptor or interface.
 * @param[in] num_samples Number of samples; positive, even and no greater
 * than twice the FIFO word capacity.
 * @return XENSIV_BGT60TRXX_STATUS_OK, XENSIV_BGT60TRXX_STATUS_COM_ERROR,
 * XENSIV_BGT60TRXX_STATUS_GSR0_ERROR or XENSIV_BGT60TRXX_STATUS_DEV_ERROR
 * if the CHIP_ID identifies an unsupported or unexpected device type.
 */
int32_t xensiv_bgt60trxx_get_fifo_data(const xensiv_bgt60trxx_t *dev, uint16_t *data, uint32_t num_samples);

/**
 * @brief Start or stop radar frame generation.
 *
 * The MAIN read-modify-write preserves bits 23:4 and writes only the
 * selected command in bits 3:0, regardless of their readback values.
 * Starting a frame checks SPI transport success, not whether the FSM started.
 * Stopping via FSM reset does not clear the FIFO. The caller manages IRQ
 * synchronization and establishes the required FIFO state before restarting.
 *
 * @param[in] dev Successfully initialized device descriptor.
 * @param[in] start True to trigger FRAME_START, false to perform an FSM reset.
 * @return XENSIV_BGT60TRXX_STATUS_OK, XENSIV_BGT60TRXX_STATUS_COM_ERROR or
 * XENSIV_BGT60TRXX_STATUS_TIMEOUT_ERROR or XENSIV_BGT60TRXX_STATUS_DEV_ERROR
 * (unexpected CHIP_ID during UTR11 FSM reset verification when start is false).
 */
int32_t xensiv_bgt60trxx_start_frame(const xensiv_bgt60trxx_t *dev, bool start);

/**
 * @brief Trigger a software reset command and wait for its completion.
 *
 * The MAIN read-modify-write preserves bits 23:4 in the write value and
 * writes only the selected command in bits 3:0. The reset itself may
 * change the register state.
 *
 * Up to XENSIV_BGT60TRXX_RESET_WAIT_TIMEOUT polling attempts (default 10)
 * are made. A minimum 1 ms platform delay is requested after the reset
 * write and between attempts. With a zero limit the reset is issued, but
 * polling and MISO restoration are skipped and TIMEOUT_ERROR is returned
 * (unless a transport error occurred first). Any SPI failure terminates the operation immediately.
 * On success, the driver requests another minimum 10 ms delay. The limit counts
 * attempts, not elapsed time; an attempt may involve several SPI reads.
 *
 * On UTR11, SW reset first restores SFCTL reset defaults with the selected
 * MISO mode and verifies CHIP_ID, GSR0 MISO mode and SFCTL R/W fields.
 * The master must support writes in reset-default mode and reads in the
 * selected mode. All three UTR11 resets then verify CHIP_ID, GSR0 MISO mode
 * and STAT0 deep sleep (PM=0 or 5). SW reset also checks MAIN R/W defaults.
 * FIFO and SW resets require FSTAT EMPTY, no FULL and no FIFO under/overflow;
 * SW reset additionally requires cleared FSTAT burst/clock-number errors.
 * GSR0 error flags are not rejected during reset verification; the FSTAT
 * checks above apply. FSM and FIFO resets tolerate flags that they do not clear.
 * Write-only MAIN bits, STAT1 and FILL_STATUS are not completion criteria.
 * These are selected state checks, not proof that the command executed if
 * the state already matched, nor verification of every reset register.
 * TR13C and UTR13D retain the legacy MAIN reset-bit polling and require
 * readable reset-default MISO; it does not independently verify reset state.
 * No previous configuration is reapplied. The descriptor itself is not
 * invalidated or updated. Before acquisition after SW reset, restore the
 * required sensor configuration and MISO mode (legacy devices). After a
 * failed reset, recover the sensor and reinitialize before normal use.
 *
 * @param[in] dev Successfully initialized device descriptor.
 * @param[in] reset_type Exactly one of XENSIV_BGT60TRXX_RESET_SW,
 * XENSIV_BGT60TRXX_RESET_FSM or XENSIV_BGT60TRXX_RESET_FIFO.
 * Any other value triggers a platform assertion before SPI access.
 * @return XENSIV_BGT60TRXX_STATUS_OK, XENSIV_BGT60TRXX_STATUS_COM_ERROR,
 * XENSIV_BGT60TRXX_STATUS_TIMEOUT_ERROR or XENSIV_BGT60TRXX_STATUS_DEV_ERROR
 * (unexpected CHIP_ID during UTR11 reset verification).
 */
int32_t xensiv_bgt60trxx_soft_reset(const xensiv_bgt60trxx_t *dev, xensiv_bgt60trxx_reset_t reset_type);

/**
 * @brief Enable or disable LFSR test data in place of ADC channel 1 data.
 *
 * On UTR11, check GSR0 and the selected MISO mode during the read-modify-write
 * and verify LFSR_EN in a subsequent SFCTL read. Other SFCTL fields are
 * preserved in the write value but are not verified. On TR13C and UTR13D,
 * check SPI transport only (no readback). On error, the sensor state may
 * already have changed; recover before continuing acquisition.
 *
 * @note ADC channel 1 must be enabled in the sensor configuration.
 * This function changes LFSR_EN only; it neither empties the FIFO nor
 * verifies the test-sequence seed. To compare against INITIAL_TEST_WORD,
 * establish a fresh sensor test sequence with no stale FIFO data before
 * starting acquisition. The supplied STM resets, configures and enables
 * test mode before starting frames.
 * @param[in] dev Successfully initialized device descriptor.
 * @param[in] enable True to enable the test sequence, false to disable it.
 * @return XENSIV_BGT60TRXX_STATUS_OK, XENSIV_BGT60TRXX_STATUS_COM_ERROR
 * (including UTR11 MISO or readback mismatch), or
 * XENSIV_BGT60TRXX_STATUS_GSR0_ERROR (UTR11).
 */
int32_t xensiv_bgt60trxx_enable_data_test_mode(const xensiv_bgt60trxx_t *dev, bool enable);

/**
 * @brief Reset the sensor via the platform RST signal.
 *
 * Does not reapply the register configuration or update the descriptor.
 * Drives RST high, low and high, requesting at least 1 ms after each
 * transition. The caller/platform must hold CSN high before, during and
 * after the reset, meeting the sensor timing requirements. Reinitialize
 * the descriptor and restore the desired MISO mode before normal access.
 * A zero-initialized descriptor with iface set is sufficient for the
 * initial hardware reset; a detected type is not required.
 *
 * @param[in] dev Device descriptor with a valid platform interface.
 */
void xensiv_bgt60trxx_hard_reset(const xensiv_bgt60trxx_t *dev);

/**
 * @brief Generate the next 12-bit LFSR test word.
 *
 * Uses the polynomial x^12+x^11+x^10+x^4+1. Start the reference sequence
 * with XENSIV_BGT60TRXX_INITIAL_TEST_WORD as the first expected sample.
 * Advance once after each matching sample. This is a software utility;
 * it does not set or read the hardware LFSR state.
 *
 * @param[in] cur_test_word Current 12-bit LFSR state. Use a nonzero seed
 * for the 4095-state sequence; zero remains zero. No range assertion is made.
 * @return Next word in the LFSR sequence.
 */
uint16_t xensiv_bgt60trxx_get_next_test_word(uint16_t cur_test_word);

#endif
