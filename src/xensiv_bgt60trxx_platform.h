/**
 * xensiv_bgt60trxx_platform.h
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

#ifndef XENSIV_BGT60TRXX_PLATFORM_H
#define XENSIV_BGT60TRXX_PLATFORM_H

/**
 * @file xensiv_bgt60trxx_platform.h
 * @brief Platform interface for the XENSIV BGT60TRxx driver.
 *
 * The platform implements SPI, reset pin control, delays, byte order reversal,
 * runtime assertions and error diagnostics. SPI transfers are synchronous.
 * The caller owns the platform interface object and transfer buffers; they must remain valid for
 * the duration of each call. Access to shared platform resources must be
 * serialized. The current FreeRTOS port uses a shared SPI buffer and is
 * intended for task context, not interrupt context. Serialize all calls
 * that share its buffer, not merely transfers to a single sensor.
 * The current LL assumes little-endian uint32_t storage: reversing a
 * command word places its most significant byte first in memory. Ports
 * to big-endian CPUs require an explicit review of the LL wire encoding.
 *
 * SPI return codes are defined in xensiv_bgt60trxx.h.
 */

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief Set the sensor RST pin level.
 *
 * The caller/platform must keep CSN high throughout the reset sequence
 * and its required setup and hold intervals.
 *
 * @param[in] iface Platform interface.
 * @param[in] val Pin level (true = high, false = low).
 */
void xensiv_bgt60trxx_platform_rst_set(const void *iface, bool val);

/**
 * @brief Perform a synchronous full-duplex SPI register transfer.
 *
 * Keep chip select asserted for the entire transfer. Either buffer may be
 * NULL, but not both. A NULL transmit buffer selects dummy bytes (0xff
 * in the supplied port); a NULL receive buffer discards incoming data.
 * Each non-NULL buffer must hold at least len bytes, in SPI wire order.
 * The current port copies LL transmit bytes into an internal buffer,
 * transfers that buffer in place through the SPI HAL, and copies received
 * bytes out on success. The platform must complete or stop the transfer
 * before return; receive data is valid only on success.
 *
 * @param[in] iface Platform interface.
 * @param[in] tx_data Transmit buffer, or NULL.
 * @param[out] rx_data Receive buffer, or NULL.
 * @param[in] len Positive number of bytes to transmit and receive, within platform limits.
 * @return XENSIV_BGT60TRXX_STATUS_OK on success or
 * XENSIV_BGT60TRXX_STATUS_COM_ERROR on SPI failure.
 */
int32_t xensiv_bgt60trxx_platform_spi_transfer(void *iface, uint8_t *tx_data, uint8_t *rx_data, uint32_t len);

/**
 * @brief Read 12-bit ADC samples from the sensor FIFO in SPI burst mode.
 *
 * Transmit the four-byte command and read the FIFO payload with chip select
 * asserted continuously. Drive MOSI high while reading the payload. Two
 * samples occupy three bytes on the wire; unpack each sample into the low
 * 12 bits of one uint16_t element. On success, the command buffer contains
 * the received GSR0 error/mode bits in bits 3:0 of the numeric *fifo_cmd
 * value, as required by the driver. The supplied little-endian port
 * obtains this by receiving the four header bytes in place.
 * On failure the command and sample buffers may be modified and are invalid.
 * Complete or stop the transfer before returning. The caller must not
 * reuse either buffer while the transfer is in progress.
 *
 * @param[in] iface Platform interface.
 * @param[in,out] fifo_cmd Non-NULL four-byte burst command in SPI byte order on input;
 * received status in the low bits on output.
 * @param[out] rx_data Non-NULL buffer for at least len uint16_t samples, disjoint from fifo_cmd.
 * @param[in] len Number of 12-bit samples (positive and even, within platform limits).
 * @return XENSIV_BGT60TRXX_STATUS_OK on success or
 * XENSIV_BGT60TRXX_STATUS_COM_ERROR on SPI failure.
 */
int32_t xensiv_bgt60trxx_platform_spi_fifo_read(void *iface, uint32_t *fifo_cmd, uint16_t *rx_data, uint32_t len);

/**
 * @brief Delay for at least the requested duration for nonzero ms.
 *
 * Account for timer/tick phase and resolution so that the actual delay
 * is not shorter than requested. Scheduling may extend the delay. The
 * supplied FreeRTOS port delegates to ms_to_os_ticks() and vTaskDelay();
 * the target conversion must satisfy this minimum-delay contract.
 *
 * @param[in] ms Delay in milliseconds.
 */
void xensiv_bgt60trxx_platform_delay(uint32_t ms);

/**
 * @brief Reverse the byte order of a 32-bit value (unconditional byte swap).
 *
 * @param[in] x Value to reverse.
 * @return Value with reversed byte order.
 */
uint32_t xensiv_bgt60trxx_platform_word_reverse(uint32_t x);

/**
 * @brief Check a runtime assertion.
 *
 * A false expression indicates a fatal programming error. On false, the
 * implementation must not return control to its caller, even in release
 * builds; the driver relies on this contract before dereferencing pointers
 * or accessing hardware. On true, the function returns normally. The
 * current port delegates failure to the fatal error handler.
 *
 * @param[in] expr Assertion expression (true on success).
 */
void xensiv_bgt60trxx_platform_assert(bool expr);

/** @brief LL error classification, independent of SPI transport errors. */
typedef enum {
	XENSIV_BGT60TRXX_DIAG_GSR0,
	XENSIV_BGT60TRXX_DIAG_CHIP_ID,
	XENSIV_BGT60TRXX_DIAG_MISO_MODE,
	XENSIV_BGT60TRXX_DIAG_READBACK,
	XENSIV_BGT60TRXX_DIAG_SOFT_RESET_TIMEOUT
} xensiv_bgt60trxx_diag_t;

/**
 * @brief Report a rejected LL operation at its error-detection site.
 *
 * Called only on LL validation failures or soft-reset polling timeout, not
 * on SPI transport failure or intermediate reset-poll mismatches. Report
 * only the first detected reason for each failed operation. Do not perform
 * SPI transactions, change sensor state or alter the LL return code here.
 * Ports not requiring diagnostics may supply a no-op implementation.
 *
 * @param[in] iface Platform interface, including during initialization.
 * @param[in] event LL error classification.
 * @param[in] gsr0 Received status byte for DIAG_GSR0 (burst bits 3:0 are
 * guaranteed by the FIFO-read contract); zero for other events.
 */
void xensiv_bgt60trxx_platform_diag(const void *iface, xensiv_bgt60trxx_diag_t event, uint8_t gsr0);

#endif
