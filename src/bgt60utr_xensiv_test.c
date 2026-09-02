/*
 * bgt60utr_xensiv_test.c
 *
 * Autors: Jan Rusnak.
 * (c) 2025 AZTech.
 */

#include <FreeRTOS.h>
#include <task.h>
#include <semphr.h>
#include <queue.h>
#include <string.h>
#include <gentyp.h>
#include "sysconf.h"
#include "board.h"
#include <mmio.h>
#include "msgconf.h"
#include "criterr.h"
#include "cmdln.h"
#include "hwerr.h"
#include "spi.h"
#include "pio.h"
#include "tools.h"
#include "xensiv_bgt60trxx_platform.h"
#include "xensiv_bgt60trxx.h"
#include "bgt60utr_xensiv_test.h"

#if BGT60UTR_SENSOR_MODE == BGT60UTR_XENSIV_TEST_MODE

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

#define NUM_SAMPLES_PER_FRAME (XENSIV_BGT60TRXX_CONF_NUM_RX_ANTENNAS *\
                               XENSIV_BGT60TRXX_CONF_NUM_CHIRPS_PER_FRAME *\
                               XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP)
#define RESET_STM_TMO_MS 5000
#define SPI_SHORT_TRANS_MAX_BYTES 4
#define SPI_SHORT_TRANS_NO_DMA_INTR FALSE
#define SPI_BUF_SIZE (((NUM_SAMPLES_PER_FRAME + 1) / 2) * 3)

struct bgt60utr_iface {
	struct spi_csel_dcs spi_csel;
	struct spi_dsc *spi_bus;
        unsigned int rst_pin;
	Pio *rst_cont;
        unsigned int irq_pin;
	Pio *irq_cont;
};

struct bgt60utr_dev {
	xensiv_bgt60trxx_t dev;
	struct bgt60utr_iface iface;
};

static struct bgt60utr_dev bgt60utr_dev;
static uint8_t spi_buf[SPI_BUF_SIZE];
static uint16_t samples[NUM_SAMPLES_PER_FRAME];
static TaskHandle_t tsk_hndl;
static p_stf_t stmf;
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

static struct {
	unsigned int stm_rst_cnt;
	unsigned int fifo_read_cnt;
	unsigned int smpl_err_cnt;
} stats;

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
	bgt60utr_dev.iface.spi_csel.ini = TRUE;
	bgt60utr_dev.iface.spi_csel.mode = 0;
	bgt60utr_dev.iface.spi_csel.csn = SPI_CSEL0;
	bgt60utr_dev.iface.spi_csel.dlybct = spi_dlybct_ns(0);
	bgt60utr_dev.iface.spi_csel.dlybs = spi_dlybs_ns(15);
	bgt60utr_dev.iface.spi_csel.scbr = spi_scbr_hz(16000000);
	bgt60utr_dev.iface.spi_csel.bits = SPI_8_BIT_TRANS;
	bgt60utr_dev.iface.spi_csel.csrise = FALSE;
	bgt60utr_dev.iface.spi_csel.no_dma_intr = SPI_SHORT_TRANS_NO_DMA_INTR;
	bgt60utr_dev.iface.spi_csel.csel_ext = FALSE;
	bgt60utr_dev.iface.spi_csel.csel_pin = BGT60UTR_CS_PIN;
	bgt60utr_dev.iface.spi_csel.csel_cont = BGT60UTR_CS_CONT;
	bgt60utr_dev.iface.spi_bus = get_spi_by_dev_id(0);
	bgt60utr_dev.iface.rst_pin = BGT60UTR_RST_PIN;
	bgt60utr_dev.iface.rst_cont = BGT60UTR_RST_CONT;
	bgt60utr_dev.iface.irq_pin = BGT60UTR_IRQ_PIN;
	bgt60utr_dev.iface.irq_cont = BGT60UTR_IRQ_CONT;
	if (NULL == (isr_sig = xSemaphoreCreateBinary())) {
		crit_err_exit(MALLOC_ERROR);
	}
	add_command_noargs("bgts", cmd_bgts);
        if (pdPASS != xTaskCreate(tsk, "BGT60UTR", BGT60UTR_TASK_STACK_SIZE, NULL,
                                  BGT60UTR_TASK_PRIO, &tsk_hndl)) {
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

	ret = xensiv_bgt60trxx_init(&bgt60utr_dev.dev, &bgt60utr_dev.iface, false);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		msg(INF, "BGT60UTR: init() error (%s)\n", err_str(ret));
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
		msg(INF, "BGT60UTR: config() error (%s)\n", err_str(ret));
		return ((gfp_t) state_error);
	}
	ret = xensiv_bgt60trxx_set_fifo_limit(&bgt60utr_dev.dev, NUM_SAMPLES_PER_FRAME);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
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
	conf_io_pin(bgt60utr_dev.iface.irq_pin, bgt60utr_dev.iface.irq_cont,
	            PIO_INPUT, PIO_PULL_DOWN_ON, PIO_INPUT_FILTER_OFF, PIO_SCHMITT_ON,
		    PIO_RISING_EDGE_INTR_CFG, PIO_END_OF_FEAT);
	if (!test_pio_intr_clbk(bgt60utr_dev.iface.irq_cont, int_isr_clbk)) {
		if (!add_pio_intr_clbk(bgt60utr_dev.iface.irq_cont, int_isr_clbk)) {
			crit_err_exit(UNEXP_PROG_STATE);
		}
	}
	return ((gfp_t) state_start_test);
}

/**
 * state_start_test
 */
static gfp_t state_start_test(void)
{
	int32_t ret;

	vTaskDelay(ms_to_os_ticks(100));
	ret = xensiv_bgt60trxx_enable_data_test_mode(&bgt60utr_dev.dev, true);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		msg(INF, "BGT60UTR: enable_data_test_mode() error (%s)\n", err_str(ret));
		return ((gfp_t) state_error);
	}
	ret = xensiv_bgt60trxx_start_frame(&bgt60utr_dev.dev, true);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		msg(INF, "BGT60UTR: start_frame() error (%s)\n", err_str(ret));
		return ((gfp_t) state_error);
	}
	frame_idx = 0;
	test_word = XENSIV_BGT60TRXX_INITIAL_TEST_WORD;
	enable_pin_intr(bgt60utr_dev.iface.irq_pin, bgt60utr_dev.iface.irq_cont);
	return ((gfp_t) state_wait_intr);
}

/**
 * state_wait_intr
 */
static gfp_t state_wait_intr(void)
{
	int32_t ret;

	xSemaphoreTake(isr_sig, portMAX_DELAY);
	ret = xensiv_bgt60trxx_get_fifo_data(&bgt60utr_dev.dev, samples, NUM_SAMPLES_PER_FRAME);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		msg(INF, "BGT60UTR: get_fifo_data() error (%s)\n", err_str(ret));
		return ((gfp_t) state_error);
	}
	stats.fifo_read_cnt++;
	for (int32_t sample_idx = 0; sample_idx < NUM_SAMPLES_PER_FRAME; ++sample_idx) {
		if (test_word != samples[sample_idx]) {
			stats.smpl_err_cnt++;
			msg(INF, "BGT60UTR: Frame %u error: Expected: %04X Received: %04X\n", frame_idx, test_word, samples[sample_idx]);
			return ((gfp_t) state_error);
		}
		test_word = xensiv_bgt60trxx_get_next_test_word(test_word);
	}
        frame_idx++;
	enable_pin_intr(bgt60utr_dev.iface.irq_pin, bgt60utr_dev.iface.irq_cont);
	return ((gfp_t) state_wait_intr);
}

/**
 * state_error
 */
static gfp_t state_error(void)
{
	msg(INF, "BGT60UTR: resetting state machine after error\n");
	vTaskDelay(ms_to_os_ticks(RESET_STM_TMO_MS));
	stats.stm_rst_cnt++;
	return ((gfp_t) state_hw_reset);
}

/**
 * tsk
 */
static void tsk(void *p)
{
	stmf = state_hw_reset;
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

	if (status & bgt60utr_dev.iface.irq_pin && is_pin_intr_enabled(bgt60utr_dev.iface.irq_pin, bgt60utr_dev.iface.irq_cont) &&
	    get_pin_lev(bgt60utr_dev.iface.irq_pin, bgt60utr_dev.iface.irq_cont) == HIGH) {
		disable_pin_intr(bgt60utr_dev.iface.irq_pin, bgt60utr_dev.iface.irq_cont);
		xSemaphoreGiveFromISR(isr_sig, &tsk_wkn);
	}
	return (tsk_wkn);
}

/**
 * xensiv_bgt60trxx_platform_rst_set
 */
void xensiv_bgt60trxx_platform_rst_set(const void *iface, bool val)
{
	if (val) {
		set_pin_lev(((const struct bgt60utr_iface *) iface)->rst_pin, ((const struct bgt60utr_iface *) iface)->rst_cont, HIGH);
	} else {
		set_pin_lev(((const struct bgt60utr_iface *) iface)->rst_pin, ((const struct bgt60utr_iface *) iface)->rst_cont, LOW);
	}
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
		len = sizeof(spi_buf);
		crit_err_exit(BAD_PARAMETER);
	}
	if (tx_data) {
		memcpy(spi_buf, tx_data, len);
	} else {
		memset(spi_buf, 0xFF, len);
	}
	if (len <= SPI_SHORT_TRANS_MAX_BYTES) {
		((struct bgt60utr_iface *) iface)->spi_csel.no_dma_intr = SPI_SHORT_TRANS_NO_DMA_INTR;
	}
	ret = spi_trans(((struct bgt60utr_iface *) iface)->spi_bus,
			&((struct bgt60utr_iface *) iface)->spi_csel,
			spi_buf, len, NULL, 0, len > SPI_SHORT_TRANS_MAX_BYTES ? TRUE : FALSE);
	if (ret) {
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

	int b_len = len + len / 2;
	if (b_len > (int) sizeof(spi_buf)) {
		crit_err_exit(BAD_PARAMETER);
	}
	memset(spi_buf, 0xFF, b_len);
	ret = spi_trans(((struct bgt60utr_iface *) iface)->spi_bus,
			&((struct bgt60utr_iface *) iface)->spi_csel,
			fifo_cmd, 4, spi_buf, b_len, TRUE);
	if (ret) {
		return (XENSIV_BGT60TRXX_STATUS_COM_ERROR);
	}
	for (size_t i = 0, j = 0, r = 0; i < len / 2; i++) {
		rx_data[r] = spi_buf[j] << 4;
		rx_data[r] |= spi_buf[j + 1] >> 4;
		rx_data[r] &= 0x0FFF;
		r++;
		rx_data[r] = spi_buf[j + 2];
		rx_data[r] |= (spi_buf[j + 1] & 0xF) << 8;
		rx_data[r] &= 0x0FFF;
		r++;
		j += 3;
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
	return (((x & 0x000000ffU) << 24) | ((x & 0x0000ff00U) <<  8) | ((x & 0x00ff0000U) >>  8) | ((x & 0xff000000U) >> 24));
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

	pr = uxTaskPriorityGet(NULL);
	vTaskPrioritySet(NULL, TASK_PRIO_HIGH);
	msg(INF, cmd_accp);
	msg(INF, "BGT60UTR cnt: fifo_read=%u smpl_err=%u\n", stats.fifo_read_cnt, stats.smpl_err_cnt);
	msg(INF, "BGT60UTR cnt: stm_rst=%u\n", stats.stm_rst_cnt);
	vTaskPrioritySet(NULL, pr);
}
#endif
