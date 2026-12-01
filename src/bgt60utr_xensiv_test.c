/*
 * bgt60utr_xensiv_test.c
 *
 * Author: Jan Rusnak.
 * (c) 2026 AZTech.
 */

#include <FreeRTOS.h>
#include <task.h>
#include <semphr.h>
#include <string.h>
#include <gentyp.h>
#include "sysconf.h"
#include "board.h"
#include "msgconf.h"
#include "criterr.h"
#include "cmdln.h"
#include "spi_hal.h"
#include "gpio_hal.h"
#include "tools.h"
#include "xensiv_bgt60trxx_platform.h"
#include "xensiv_bgt60trxx.h"
#include "bgt60utr_xensiv_test.h"

#if !defined(BGT60UTR_SENSOR_MODE) || !defined(BGT60UTR_XENSIV_TEST_MODE)
#error "BGT60UTR sensor mode configuration missing"
#elif BGT60UTR_SENSOR_MODE == BGT60UTR_XENSIV_TEST_MODE

#ifndef BGT60UTR_RESET_STM_TMO_MS
#error "BGT60UTR_RESET_STM_TMO_MS must be defined in sysconf.h"
#elif BGT60UTR_RESET_STM_TMO_MS <= 0
#error "BGT60UTR_RESET_STM_TMO_MS must be positive"
#endif

#ifndef BGT60UTR_FIFO_INTR_TMO_MS
#error "BGT60UTR_FIFO_INTR_TMO_MS must be defined in sysconf.h"
#elif BGT60UTR_FIFO_INTR_TMO_MS <= 0
#error "BGT60UTR_FIFO_INTR_TMO_MS must be positive"
#endif

#if BGT60UTR_SPI_SCK_HZ <= 0 || BGT60UTR_SPI_SCK_HZ >= 25000000
#error "BGT60UTR_SPI_SCK_HZ must be positive and below 25 MHz for standard MISO"
#endif

#if BGT60UTR_SPI_DLY_BCS_NS < 9
#error "BGT60UTR_SPI_DLY_BCS_NS must be at least 9 ns"
#endif

#define XENSIV_BGT60TRXX_CONF_DEVICE (XENSIV_DEVICE_BGT60UTR11AIP)
#define XENSIV_BGT60TRXX_CONF_START_FREQ_HZ (61020099000)
#define XENSIV_BGT60TRXX_CONF_END_FREQ_HZ (61479903000)
#define XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP (128)
#define XENSIV_BGT60TRXX_CONF_NUM_CHIRPS_PER_FRAME (1)
#define XENSIV_BGT60TRXX_CONF_NUM_RX_ANTENNAS (1)
#define XENSIV_BGT60TRXX_CONF_NUM_TX_ANTENNAS (1)
#define XENSIV_BGT60TRXX_CONF_SAMPLE_RATE (2352941)
#define XENSIV_BGT60TRXX_CONF_CHIRP_REPETITION_TIME_S (6.21125e-05)
#define XENSIV_BGT60TRXX_CONF_FRAME_REPETITION_TIME_S (0.00500949)
#define XENSIV_BGT60TRXX_CONF_NUM_REGS (40)

static const uint32_t register_list[] = {
	0x11c0e20UL,
	0x3088210UL,
	0x9e967fdUL,
	0xb4805b4UL,
	0xd1087ffUL,
	0x11000000UL,
	0x13000000UL,
	0x15000000UL,
	0x17d0d9e0UL,
	0x19000000UL,
	0x1b000000UL,
	0x1d000000UL,
	0x1f000960UL,
	0x21003c51UL,
	0x2314001fUL,
	0x25000032UL,
	0x2d000490UL,
	0x3b000480UL,
	0x49000480UL,
	0x57000480UL,
	0x5911be0eUL,
	0x5b44c40aUL,
	0x5d000000UL,
	0x5fbf3e1eUL,
	0x61f5208aUL,
	0x630000a4UL,
	0x65000252UL,
	0x67000080UL,
	0x69000000UL,
	0x6b000000UL,
	0x6d000000UL,
	0x6f093910UL,
	0x7f000100UL,
	0x8f000100UL,
	0x9f000100UL,
	0xa10a0000UL,
	0xad000000UL,
	0xb7000000UL,
	0xbf000400UL,
	0xc1000827UL,
};

_Static_assert(sizeof(register_list) / sizeof(register_list[0]) ==
	XENSIV_BGT60TRXX_CONF_NUM_REGS, "BGT60UTR register count mismatch");

#define NUM_SAMPLES_PER_FRAME (XENSIV_BGT60TRXX_CONF_NUM_RX_ANTENNAS * \
	XENSIV_BGT60TRXX_CONF_NUM_CHIRPS_PER_FRAME * XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP)

/* LFSR replaces ADC1 data only. The generated registers must select ADC1. */
#if XENSIV_BGT60TRXX_CONF_NUM_RX_ANTENNAS != 1
#error "BGT60UTR LFSR test requires one RX antenna (ADC1)"
#elif XENSIV_BGT60TRXX_CONF_NUM_CHIRPS_PER_FRAME <= 0 || XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP <= 0
#error "BGT60UTR chirps per frame and samples per chirp must be positive"
#elif XENSIV_BGT60TRXX_CONF_NUM_CHIRPS_PER_FRAME > \
	(2048U * XENSIV_BGT60TRXX_NUM_SAMPLES_FIFO_WORD) / XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP
#error "BGT60UTR samples per frame exceed UTR11 FIFO capacity"
#elif NUM_SAMPLES_PER_FRAME % XENSIV_BGT60TRXX_NUM_SAMPLES_FIFO_WORD != 0
#error "BGT60UTR samples per frame must be even"
#endif

#define SPI_SHORT_TRANS_MAX_BYTES 4
#define SPI_HAL_SHORT_TRANS SPI_HAL_POLL
#define SPI_HAL_LONG_TRANS SPI_HAL_DMA
#define SPI_FIFO_BUF_SIZE ((NUM_SAMPLES_PER_FRAME / XENSIV_BGT60TRXX_NUM_SAMPLES_FIFO_WORD) * \
	XENSIV_BGT60TRXX_FIFO_WORD_SIZE_BYTES)
#define SPI_BUF_SIZE (SPI_FIFO_BUF_SIZE < 4U ? 4U : SPI_FIFO_BUF_SIZE)

struct bgt60utr_iface {
	struct spi_hal_dev spi;
	unsigned int rst_pin;
	void *rst_cont;
	unsigned int irq_pin;
	void *irq_cont;
};

struct bgt60utr_dev {
	xensiv_bgt60trxx_t dev;
	struct bgt60utr_iface iface;
};

static struct bgt60utr_dev bgt60utr_dev;
static uint8_t spi_buf[SPI_BUF_SIZE];
static uint16_t samples[NUM_SAMPLES_PER_FRAME];
static SemaphoreHandle_t isr_sig;
static uint32_t frame_idx;
static uint16_t test_word;

static const struct txt_item bgt60utr_err[] = {
	{XENSIV_BGT60TRXX_STATUS_OK, "STATUS_OK"},
	{XENSIV_BGT60TRXX_STATUS_COM_ERROR, "COM_ERROR"},
	{XENSIV_BGT60TRXX_STATUS_DEV_ERROR, "DEV_ERROR"},
	{XENSIV_BGT60TRXX_STATUS_TIMEOUT_ERROR, "TIMEOUT_ERROR"},
	{XENSIV_BGT60TRXX_STATUS_GSR0_ERROR, "GSR0_ERROR"},
	{0, NULL}
};

struct bgt60utr_test_stats {
	unsigned int stm_rst_cnt;
	unsigned int fifo_read_cnt;
	unsigned int smpl_err_cnt;
	unsigned int init_err_cnt;
	unsigned int cfg_err_cnt;
	unsigned int fifo_limit_err_cnt;
	unsigned int test_mode_err_cnt;
	unsigned int start_err_cnt;
	unsigned int fifo_err_cnt;
	unsigned int wait_int_tmo_cnt;
	unsigned int spi_err_cnt;
	int spi_ret;
	unsigned int smpl_err_frame;
	unsigned int smpl_err_sample;
	uint16_t smpl_err_expected;
	uint16_t smpl_err_received;
	unsigned int gsr0_err_cnt;
	unsigned int clk_err_cnt;
	unsigned int burst_err_cnt;
	unsigned int fou_err_cnt;
	unsigned int chip_id_err_cnt;
	unsigned int miso_mode_err_cnt;
	unsigned int readback_err_cnt;
	unsigned int soft_rst_tmo_cnt;
	uint8_t last_gsr0;
};

static struct bgt60utr_test_stats stats;

static gfp_t state_hw_reset(void);
static gfp_t state_init(void);
static gfp_t state_config(void);
static gfp_t state_config_intr(void);
static gfp_t state_start_test(void);
static gfp_t state_wait_intr(void);
static gfp_t state_error(void);
static void tsk(void *p);
static BaseType_t int_isr_clbk(uint32_t status);
static const char *err_str(int err);
static void cmd_bgts(void);

/**
 * init_bgt60utr_xensiv_test
 */
void init_bgt60utr_xensiv_test(void)
{
	bgt60utr_dev.iface.spi.cfg.spi_bus_id = BGT60UTR_SPI_BUS_ID;
	bgt60utr_dev.iface.spi.cfg.dly_bct_ns = BGT60UTR_SPI_DLY_BCT_NS;
	bgt60utr_dev.iface.spi.cfg.dly_bcs_ns = BGT60UTR_SPI_DLY_BCS_NS;
	bgt60utr_dev.iface.spi.cfg.sck_hz = BGT60UTR_SPI_SCK_HZ;
	bgt60utr_dev.iface.spi.cfg.csel_num = BGT60UTR_SPI_CSEL_NUM;
	bgt60utr_dev.iface.spi.cfg.csel_cont = gpio_hal_get_ctrl(BGT60UTR_CS_CONT_ID);
	bgt60utr_dev.iface.spi.cfg.csel_pin = BGT60UTR_CS_PIN_ID;
	bgt60utr_dev.iface.spi.cfg.mode = SPI_HAL_MODE0;
	bgt60utr_dev.iface.spi.cfg.bits_trans = SPI_HAL_8_BIT_TRANS;
	bgt60utr_dev.iface.spi.cfg.cs_rise = false;
	spi_hal_dev_init(&bgt60utr_dev.iface.spi);
	bgt60utr_dev.iface.rst_pin = BGT60UTR_RST_PIN_ID;
	bgt60utr_dev.iface.rst_cont = gpio_hal_get_ctrl(BGT60UTR_RST_CONT_ID);
	bgt60utr_dev.iface.irq_pin = BGT60UTR_IRQ_PIN_ID;
	bgt60utr_dev.iface.irq_cont = gpio_hal_get_ctrl(BGT60UTR_IRQ_CONT_ID);
	if ((isr_sig = xSemaphoreCreateBinary()) == NULL) {
		crit_err_exit(MALLOC_ERROR);
	}
	add_command_noargs("bgts", cmd_bgts);
	if (xTaskCreate(tsk, "BGT60UTR", BGT60UTR_TASK_STACK_SIZE, NULL,
			BGT60UTR_TASK_PRIO, NULL) != pdPASS) {
		crit_err_exit(MALLOC_ERROR);
	}
}

/**
 * state_hw_reset
 */
static gfp_t state_hw_reset(void)
{
	xensiv_bgt60trxx_platform_rst_set(&bgt60utr_dev.iface, true);
	xensiv_bgt60trxx_platform_delay(2);
	xensiv_bgt60trxx_platform_rst_set(&bgt60utr_dev.iface, false);
	xensiv_bgt60trxx_platform_delay(2);
	xensiv_bgt60trxx_platform_rst_set(&bgt60utr_dev.iface, true);
	xensiv_bgt60trxx_platform_delay(2);
	return ((gfp_t) state_init);
}

/**
 * state_init
 */
static gfp_t state_init(void)
{
	int32_t ret;

	ret = xensiv_bgt60trxx_init_utr11_from_reset(&bgt60utr_dev.dev, &bgt60utr_dev.iface, false);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		stats.init_err_cnt++;
		msg(INF, "BGT60UTR: init_utr11_from_reset() error (%s)\n", err_str(ret));
		return ((gfp_t) state_error);
	}
	return ((gfp_t) state_config);
}

/**
 * state_config
 */
static gfp_t state_config(void)
{
	int32_t ret;

	ret = xensiv_bgt60trxx_config(&bgt60utr_dev.dev, register_list, XENSIV_BGT60TRXX_CONF_NUM_REGS);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		stats.cfg_err_cnt++;
		msg(INF, "BGT60UTR: config() error (%s)\n", err_str(ret));
		return ((gfp_t) state_error);
	}
	ret = xensiv_bgt60trxx_set_fifo_limit(&bgt60utr_dev.dev, NUM_SAMPLES_PER_FRAME);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		stats.fifo_limit_err_cnt++;
		msg(INF, "BGT60UTR: set_fifo_limit() error (%s)\n", err_str(ret));
		return ((gfp_t) state_error);
	}
	msg(INF, "BGT60UTR: Config done (DATA_TEST_MODE)\n");
	return ((gfp_t) state_config_intr);
}

/**
 * state_config_intr
 */
static gfp_t state_config_intr(void)
{
	void *ctrl = bgt60utr_dev.iface.irq_cont;
	unsigned int pin = bgt60utr_dev.iface.irq_pin;

	gpio_hal_intr_disable(ctrl, pin);
	gpio_hal_set_dir(ctrl, pin, GPIO_HAL_DIR_INPUT);
	gpio_hal_set_pull(ctrl, pin, GPIO_HAL_PULL_DOWN);
	gpio_hal_set_filter(ctrl, pin, GPIO_HAL_FILTER_NONE);
	gpio_hal_set_schmitt(ctrl, pin, TRUE);
	gpio_hal_intr_config(ctrl, pin, GPIO_HAL_INTR_LEVEL_HIGH);
	if (!gpio_hal_isr_registered(ctrl, int_isr_clbk)) {
		gpio_hal_isr_register(ctrl, int_isr_clbk);
	}
	return ((gfp_t) state_start_test);
}

/**
 * state_start_test
 */
static gfp_t state_start_test(void)
{
	int32_t ret;

	(void) xSemaphoreTake(isr_sig, 0);
	vTaskDelay(ms_to_os_ticks(100));
	ret = xensiv_bgt60trxx_enable_data_test_mode(&bgt60utr_dev.dev, true);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		stats.test_mode_err_cnt++;
		msg(INF, "BGT60UTR: enable_data_test_mode() error (%s)\n", err_str(ret));
		return ((gfp_t) state_error);
	}
	ret = xensiv_bgt60trxx_start_frame(&bgt60utr_dev.dev, true);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		stats.start_err_cnt++;
		msg(INF, "BGT60UTR: start_frame() error (%s)\n", err_str(ret));
		return ((gfp_t) state_error);
	}
	frame_idx = 0;
	test_word = XENSIV_BGT60TRXX_INITIAL_TEST_WORD;
	gpio_hal_intr_enable(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin);
	return ((gfp_t) state_wait_intr);
}

/**
 * state_wait_intr
 */
static gfp_t state_wait_intr(void)
{
	int32_t ret;

	if (xSemaphoreTake(isr_sig, ms_to_os_ticks(BGT60UTR_FIFO_INTR_TMO_MS)) != pdTRUE) {
		stats.wait_int_tmo_cnt++;
		msg(INF, "BGT60UTR: FIFO interrupt timeout\n");
		return ((gfp_t) state_error);
	}
	ret = xensiv_bgt60trxx_get_fifo_data(&bgt60utr_dev.dev, samples, NUM_SAMPLES_PER_FRAME);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		stats.fifo_err_cnt++;
		msg(INF, "BGT60UTR: get_fifo_data() error (%s)\n", err_str(ret));
		return ((gfp_t) state_error);
	}
	stats.fifo_read_cnt++;
	for (int32_t sample_idx = 0; sample_idx < NUM_SAMPLES_PER_FRAME; ++sample_idx) {
		if (test_word != samples[sample_idx]) {
			taskENTER_CRITICAL();
			stats.smpl_err_cnt++;
			stats.smpl_err_frame = frame_idx;
			stats.smpl_err_sample = (unsigned int) sample_idx;
			stats.smpl_err_expected = test_word;
			stats.smpl_err_received = samples[sample_idx];
			taskEXIT_CRITICAL();
			msg(INF, "BGT60UTR: Frame %u sample %u error: Expected: %04X Received: %04X\n",
			    (unsigned int) frame_idx, (unsigned int) sample_idx,
			    (unsigned int) test_word, (unsigned int) samples[sample_idx]);
			return ((gfp_t) state_error);
		}
		test_word = xensiv_bgt60trxx_get_next_test_word(test_word);
	}
	frame_idx++;
	gpio_hal_intr_enable(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin);
	return ((gfp_t) state_wait_intr);
}

/**
 * state_error
 */
static gfp_t state_error(void)
{
	gpio_hal_intr_disable(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin);
	(void) xSemaphoreTake(isr_sig, 0);
	msg(INF, "BGT60UTR: resetting state machine after error\n");
	vTaskDelay(ms_to_os_ticks(BGT60UTR_RESET_STM_TMO_MS));
	stats.stm_rst_cnt++;
	return ((gfp_t) state_hw_reset);
}

/**
 * tsk
 */
static void tsk(void *p)
{
	p_stf_t stmf = state_hw_reset;

	while (TRUE) {
		stmf = (p_stf_t) (*stmf)();
	}
}

/**
 * int_isr_clbk
 */
static BaseType_t int_isr_clbk(uint32_t status)
{
	BaseType_t tsk_wkn = pdFALSE;

	if ((status & bgt60utr_dev.iface.irq_pin) &&
	    gpio_hal_is_intr_enabled(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin) &&
	    gpio_hal_get_input(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin) == GPIO_HAL_HIGH) {
		gpio_hal_intr_disable(bgt60utr_dev.iface.irq_cont, bgt60utr_dev.iface.irq_pin);
		xSemaphoreGiveFromISR(isr_sig, &tsk_wkn);
	}
	return (tsk_wkn);
}

/**
 * xensiv_bgt60trxx_platform_rst_set
 */
void xensiv_bgt60trxx_platform_rst_set(const void *iface, bool val)
{
	const struct bgt60utr_iface *bgt_iface = iface;

	gpio_hal_set_level(bgt_iface->rst_cont, bgt_iface->rst_pin, val ? GPIO_HAL_HIGH : GPIO_HAL_LOW);
}

/**
 * xensiv_bgt60trxx_platform_spi_transfer
 */
int32_t xensiv_bgt60trxx_platform_spi_transfer(void *iface, uint8_t *tx_data, uint8_t *rx_data, uint32_t len)
{
	int ret;

	if (tx_data == NULL && rx_data == NULL) {
		crit_err_exit(BAD_PARAMETER);
	}
	if (len > sizeof(spi_buf)) {
		crit_err_exit(BAD_PARAMETER);
	}
	if (tx_data) {
		memcpy(spi_buf, tx_data, len);
	} else {
		memset(spi_buf, 0xFF, len);
	}
	ret = spi_hal_xfer(&((struct bgt60utr_iface *) iface)->spi,
			   len > SPI_SHORT_TRANS_MAX_BYTES ? SPI_HAL_LONG_TRANS : SPI_HAL_SHORT_TRANS,
			   spi_buf, (int) len, NULL, 0);
	if (ret) {
		taskENTER_CRITICAL();
		stats.spi_err_cnt++;
		stats.spi_ret = ret;
		taskEXIT_CRITICAL();
		return (XENSIV_BGT60TRXX_STATUS_COM_ERROR);
	}
	if (rx_data) {
		memcpy(rx_data, spi_buf, len);
	}
	return (XENSIV_BGT60TRXX_STATUS_OK);
}

/**
 * xensiv_bgt60trxx_platform_spi_fifo_read
 */
int32_t xensiv_bgt60trxx_platform_spi_fifo_read(void *iface, uint32_t *fifo_cmd, uint16_t *rx_data, uint32_t len)
{
	int ret;

	if (len > (sizeof(spi_buf) / XENSIV_BGT60TRXX_FIFO_WORD_SIZE_BYTES) *
	    XENSIV_BGT60TRXX_NUM_SAMPLES_FIFO_WORD) {
		crit_err_exit(BAD_PARAMETER);
	}
	size_t b_len = len + len / XENSIV_BGT60TRXX_NUM_SAMPLES_FIFO_WORD;
	memset(spi_buf, 0xFF, b_len);
	ret = spi_hal_xfer(&((struct bgt60utr_iface *) iface)->spi,
			   SPI_HAL_LONG_TRANS, fifo_cmd, XENSIV_BGT60TRXX_SPI_BURST_HEADER_SIZE_BYTES,
			   spi_buf, (int) b_len);
	if (ret) {
		taskENTER_CRITICAL();
		stats.spi_err_cnt++;
		stats.spi_ret = ret;
		taskEXIT_CRITICAL();
		return (XENSIV_BGT60TRXX_STATUS_COM_ERROR);
	}
	for (size_t i = 0, j = 0, r = 0; i < len / XENSIV_BGT60TRXX_NUM_SAMPLES_FIFO_WORD; i++) {
		uint32_t b = spi_buf[j + 1];
		rx_data[r++] = (uint16_t) (((uint32_t) spi_buf[j] << 4) | (b >> 4));
		rx_data[r++] = (uint16_t) (((b & 0x0fU) << 8) | spi_buf[j + 2]);
		j += XENSIV_BGT60TRXX_FIFO_WORD_SIZE_BYTES;
	}
	return (XENSIV_BGT60TRXX_STATUS_OK);
}

/**
 * xensiv_bgt60trxx_platform_delay
 */
void xensiv_bgt60trxx_platform_delay(uint32_t ms)
{
	vTaskDelay(ms_to_os_ticks(ms));
}

/**
 * xensiv_bgt60trxx_platform_word_reverse
 */
uint32_t xensiv_bgt60trxx_platform_word_reverse(uint32_t x)
{
	return (((x & 0x000000ffU) << 24) |
		((x & 0x0000ff00U) << 8) |
		((x & 0x00ff0000U) >> 8) |
		((x & 0xff000000U) >> 24));
}

/**
 * xensiv_bgt60trxx_platform_assert
 */
void xensiv_bgt60trxx_platform_assert(bool expr)
{
	if (!expr) {
		crit_err_exit(UNEXP_PROG_STATE);
	}
}

/**
 * xensiv_bgt60trxx_platform_diag
 */
void xensiv_bgt60trxx_platform_diag(const void *iface, xensiv_bgt60trxx_diag_t event, uint8_t gsr0)
{
	(void) iface;
	taskENTER_CRITICAL();
	switch (event) {
	case XENSIV_BGT60TRXX_DIAG_GSR0 :
		stats.gsr0_err_cnt++;
		if (gsr0 & XENSIV_BGT60TRXX_REG_GSR0_CLK_NUM_ERR_MSK) {
			stats.clk_err_cnt++;
		}
		if (gsr0 & XENSIV_BGT60TRXX_REG_GSR0_SPI_BURST_ERR_MSK) {
			stats.burst_err_cnt++;
		}
		if (gsr0 & XENSIV_BGT60TRXX_REG_GSR0_FOU_ERR_MSK) {
			stats.fou_err_cnt++;
		}
		stats.last_gsr0 = gsr0;
		break;
	case XENSIV_BGT60TRXX_DIAG_CHIP_ID :
		stats.chip_id_err_cnt++;
		break;
	case XENSIV_BGT60TRXX_DIAG_MISO_MODE :
		stats.miso_mode_err_cnt++;
		break;
	case XENSIV_BGT60TRXX_DIAG_READBACK :
		stats.readback_err_cnt++;
		break;
	case XENSIV_BGT60TRXX_DIAG_SOFT_RESET_TIMEOUT :
		stats.soft_rst_tmo_cnt++;
		break;
	}
	taskEXIT_CRITICAL();
}

/**
 * err_str
 */
static const char *err_str(int err)
{
	return (find_txt_item(err, bgt60utr_err, "ERROR_NDEF"));
}

/**
 * cmd_bgts
 */
static void cmd_bgts(void)
{
	UBaseType_t pr;
	struct bgt60utr_test_stats snapshot;

	pr = uxTaskPriorityGet(NULL);
	vTaskPrioritySet(NULL, TASK_PRIO_HIGH);
	taskENTER_CRITICAL();
	snapshot = stats;
	taskEXIT_CRITICAL();
	msg(INF, cmd_accp);
	msg(INF, "BGT60UTR cnt: fifo_read=%u smpl_err=%u\n", snapshot.fifo_read_cnt, snapshot.smpl_err_cnt);
	msg(INF, "BGT60UTR cnt: stm_rst=%u wait_int_tmo=%u\n", snapshot.stm_rst_cnt, snapshot.wait_int_tmo_cnt);
	msg(INF, "BGT60UTR STM err: init=%u cfg=%u fifo_limit=%u\n",
	    snapshot.init_err_cnt, snapshot.cfg_err_cnt, snapshot.fifo_limit_err_cnt);
	msg(INF, "BGT60UTR STM err: test_mode=%u start=%u fifo=%u\n",
	    snapshot.test_mode_err_cnt, snapshot.start_err_cnt, snapshot.fifo_err_cnt);
	msg(INF, "BGT60UTR SPI err: spi=%u spi_ret=%d\n", snapshot.spi_err_cnt, snapshot.spi_ret);
	msg(INF, "BGT60UTR LL err: chip_id=%u miso_mode=%u readback=%u\n",
	    snapshot.chip_id_err_cnt, snapshot.miso_mode_err_cnt, snapshot.readback_err_cnt);
	msg(INF, "BGT60UTR LL err: soft_rst_tmo=%u\n", snapshot.soft_rst_tmo_cnt);
	msg(INF, "BGT60UTR GSR0 err: total=%u clk=%u burst=%u fou=%u last=0x%02X\n",
	    snapshot.gsr0_err_cnt, snapshot.clk_err_cnt, snapshot.burst_err_cnt,
	    snapshot.fou_err_cnt, (unsigned int) snapshot.last_gsr0);
	if (snapshot.smpl_err_cnt) {
		msg(INF, "BGT60UTR last mismatch: frame=%u sample=%u exp=%04X got=%04X\n",
		    snapshot.smpl_err_frame, snapshot.smpl_err_sample,
		    (unsigned int) snapshot.smpl_err_expected, (unsigned int) snapshot.smpl_err_received);
	}
	vTaskPrioritySet(NULL, pr);
}

#endif
