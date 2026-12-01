/**
 * bgt60utr_xensiv_test.h
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#ifndef BGT60UTR_XENSIV_TEST_H
#define BGT60UTR_XENSIV_TEST_H

/**
 * @file bgt60utr_xensiv_test.h
 * @brief FreeRTOS BGT60UTR11 FIFO/LFSR data-path test via SPI and GPIO HAL.
 *
 * Intended for digital data-path testing, not application sample delivery.
 * Hardware verification is limited to UTR11AIP DIGITAL_ID=0x07, RF_ID=0x0c
 * on the SAM4S standard-MISO port. See README.md for verification scope.
 *
 * Built when BGT60UTR_SENSOR_MODE == BGT60UTR_XENSIV_TEST_MODE in sysconf.h.
 * The STM owns one sensor descriptor, one system-lifetime task and a binary
 * interrupt semaphore. It resets and configures the sensor, enables LFSR
 * data-test mode and verifies every sample read from the FIFO. The diagnostic
 * command "bgts" reports cumulative FIFO reads, sample errors, recovery
 * restarts and detailed STM, SPI and LL error diagnostics. A communication
 * error, FIFO interrupt timeout or sample mismatch
 * triggers a hardware-reset recovery after the configured delay.
 *
 * @section bgt60utr_xensiv_board Board configuration (board.h)
 * - BGT60UTR_SPI_BUS_ID, BGT60UTR_SPI_CSEL_NUM: SPI HAL bus and CS identifiers.
 * - BGT60UTR_CS_CONT_ID, BGT60UTR_CS_PIN_ID: CS controller index and pin mask.
 * - BGT60UTR_RST_CONT_ID, BGT60UTR_RST_PIN_ID: reset controller index and pin mask.
 * - BGT60UTR_IRQ_CONT_ID, BGT60UTR_IRQ_PIN_ID: IRQ controller index and pin mask.
 *
 * @section bgt60utr_xensiv_config Build configuration (sysconf.h)
 * - BGT60UTR_SENSOR_MODE, BGT60UTR_XENSIV_TEST_MODE: mode selection.
 * - BGT60UTR_TASK_STACK_SIZE, BGT60UTR_TASK_PRIO: task stack depth in
 *   StackType_t units and priority.
 * - BGT60UTR_SPI_SCK_HZ: positive requested SPI clock below 25 MHz.
 * - BGT60UTR_SPI_DLY_BCT_NS, BGT60UTR_SPI_DLY_BCS_NS: SPI timing in ns;
 *   CS-to-clock delay must be at least 9 ns.
 * - BGT60UTR_FIFO_INTR_TMO_MS: positive FIFO interrupt timeout in ms.
 * - BGT60UTR_RESET_STM_TMO_MS: positive recovery delay in ms.
 *
 * The STM uses mode 0, 8-bit units, standard MISO, held CS, polling for
 * register access and DMA for FIFO bursts. IRQ is high-level triggered.
 * The board must provide SPI pinmux, idle-high CS and an output reset pin.
 * HAL SPI/GPIO backends and shared-bus arbitration must be available. The IRQ
 * priority must permit FreeRTOS FromISR API calls. The target tick conversion
 * must satisfy the minimum-delay contract.
 * The generated radar configuration must use ADC1 only. Compile-time checks
 * require one RX antenna, positive chirp/sample counts and an even frame
 * sample count not exceeding the UTR11 FIFO capacity (4096 samples). These
 * checks do not validate the ADC selection in the register list.
 */

/**
 * @brief Initialize and start the BGT60UTR11 FIFO/LFSR test task.
 *
 * Initializes one SPI HAL device, creates the FIFO semaphore, registers
 * the diagnostic command and creates the test task. Does not wait for
 * sensor initialization or the first frame.
 *
 * @pre Call once at startup outside ISR context with XENSIV Test mode
 *      selected, after board and HAL initialization. The STM must have
 *      exclusive access to the sensor and its platform buffers.
 * @note The SPI HAL device and RTOS objects have system lifetime; recovery
 *       does not reallocate them. Allocation failures are fatal.
 * @note Implemented only when XENSIV Test mode is selected.
 */
void init_bgt60utr_xensiv_test(void);

#endif
