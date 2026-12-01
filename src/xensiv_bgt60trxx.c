/*
 * xensiv_bgt60trxx.c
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

#include <stddef.h>
#include "xensiv_bgt60trxx.h"
#include "xensiv_bgt60trxx_platform.h"

#define XENSIV_BGT60TRXX_SPI_REG_XFER_LEN_BYTES (4U)
#define XENSIV_BGT60TRXX_SOFT_RESET_DELAY_MS (10U)
#define XENSIV_BGT60TRXX_RESET_POLL_DELAY_MS (1U)
#define XENSIV_BGT60TRXX_MAIN_CMD_MSK (XENSIV_BGT60TRXX_REG_MAIN_FRAME_START_MSK | \
	XENSIV_BGT60TRXX_REG_MAIN_RESET_MSK)
/* UTR11 datasheet V1.4, MAIN R/W bits only (23:19, 16, 11, 9:4). */
#define XENSIV_BGT60TRXX_MAIN_RESET_UTR11 (0x1c0b00UL)
#define XENSIV_BGT60TRXX_MAIN_RW_MSK_UTR11 (0xf90bf0UL)
#define XENSIV_BGT60TRXX_MAIN_SPI_BC_MODE_UTR11 (0x000010UL)
#define XENSIV_BGT60TRXX_STAT0_PM_DS_RESET (0U)
#define XENSIV_BGT60TRXX_STAT0_PM_DS (5U)
#define XENSIV_BGT60TRXX_FSTAT_FIFO_RESET_MSK (XENSIV_BGT60TRXX_REG_FSTAT_EMPTY_MSK | \
	XENSIV_BGT60TRXX_REG_FSTAT_FULL_MSK | XENSIV_BGT60TRXX_REG_FSTAT_FUF_ERR_MSK | \
	XENSIV_BGT60TRXX_REG_FSTAT_FOF_ERR_MSK)
#define XENSIV_BGT60TRXX_FSTAT_SW_RESET_MSK (XENSIV_BGT60TRXX_FSTAT_FIFO_RESET_MSK | \
	XENSIV_BGT60TRXX_REG_FSTAT_CLK_NUM_ERR_MSK | XENSIV_BGT60TRXX_REG_FSTAT_SPI_BURST_ERR_MSK)
#define XENSIV_BGT60TRXX_SFCTL_RESET_UTR11 (0x796000UL)
#define XENSIV_BGT60TRXX_SFCTL_RW_MSK_UTR11 (XENSIV_BGT60TRXX_REG_SFCTL_FIFO_CREF_MSK | \
	XENSIV_BGT60TRXX_REG_SFCTL_FIFO_PD_MODE_UTR11_MSK | XENSIV_BGT60TRXX_REG_SFCTL_MISO_HS_READ_MSK | \
	XENSIV_BGT60TRXX_REG_SFCTL_LFSR_EN_MSK | XENSIV_BGT60TRXX_REG_SFCTL_PREFIX_EN_MSK | \
	XENSIV_BGT60TRXX_REG_SFCTL_PAD_MODE_UTR11_MSK)
#define XENSIV_BGT60TRXX_SPI_WR_OP_MSK (0x01000000UL)
#define XENSIV_BGT60TRXX_SPI_GSR0_ERR_MSK (XENSIV_BGT60TRXX_REG_GSR0_FOU_ERR_MSK | \
	XENSIV_BGT60TRXX_REG_GSR0_SPI_BURST_ERR_MSK | XENSIV_BGT60TRXX_REG_GSR0_CLK_NUM_ERR_MSK)
#define XENSIV_BGT60TRXX_SPI_REGADR_MSK (0xFE000000UL)
#define XENSIV_BGT60TRXX_SPI_REGADR_POS (25U)
#define XENSIV_BGT60TRXX_SPI_DATA_MSK (0x00FFFFFFUL)
#define XENSIV_BGT60TRXX_SPI_DATA_POS (0U)
#define XENSIV_BGT60TRXX_SPI_BURST_MODE_CMD (0xFF000000UL)
#define XENSIV_BGT60TRXX_SPI_BURST_MODE_SADR_POS (17U)

struct xensiv_bgt60trxx_type {
	uint32_t fifo_addr;
	uint16_t fifo_size;
	xensiv_bgt60trxx_device_t device;
	uint8_t fstat_addr;
};

static const struct xensiv_bgt60trxx_type bgt60trxx_types[] = {
	{
		.fifo_addr = XENSIV_BGT60TRXX_REG_FIFO_TR13C,
		.fifo_size = 8192U,
		.device = XENSIV_DEVICE_BGT60TR13C,
		.fstat_addr = XENSIV_BGT60TRXX_REG_FSTAT_TR13C
	},
	{
		.fifo_addr = XENSIV_BGT60TRXX_REG_FIFO_UTR13D,
		.fifo_size = 8192U,
		.device = XENSIV_DEVICE_BGT60UTR13D,
		.fstat_addr = XENSIV_BGT60TRXX_REG_FSTAT_UTR13D
	},
	{
		.fifo_addr = XENSIV_BGT60TRXX_REG_FIFO_UTR11,
		.fifo_size = 2048U,
		.device = XENSIV_DEVICE_BGT60UTR11,
		.fstat_addr = XENSIV_BGT60TRXX_REG_FSTAT_UTR11
	}
};

/**
 * detect_device_type
 */
static xensiv_bgt60trxx_device_t detect_device_type(uint32_t chipid)
{
	uint32_t chip_id_digital = (chipid & XENSIV_BGT60TRXX_REG_CHIP_ID_DIGITAL_ID_MSK) >>
		XENSIV_BGT60TRXX_REG_CHIP_ID_DIGITAL_ID_POS;
	/* UTR11 reserves CHIP_ID bits 23:16; TR13C uses them. */
	uint32_t chip_id_digital_utr11 = (chipid & XENSIV_BGT60TRXX_REG_CHIP_ID_DIGITAL_ID_UTR11_MSK) >>
		XENSIV_BGT60TRXX_REG_CHIP_ID_DIGITAL_ID_POS;
	uint32_t chip_id_rf = (chipid & XENSIV_BGT60TRXX_REG_CHIP_ID_RF_ID_MSK) >>
		XENSIV_BGT60TRXX_REG_CHIP_ID_RF_ID_POS;

	if ((chip_id_digital == 3U) && (chip_id_rf == 3U)) {
		return (XENSIV_DEVICE_BGT60TR13C);
	} else if ((chip_id_digital == 6U) && ((chip_id_rf == 6U) || (chip_id_rf == 11U))) {
		return (XENSIV_DEVICE_BGT60UTR13D);
	} else if ((chip_id_digital_utr11 == 7U) && ((chip_id_rf == 7U) || (chip_id_rf == 9U) || (chip_id_rf == 12U))) {
		return (XENSIV_DEVICE_BGT60UTR11);
	} else if ((chip_id_digital_utr11 == 8U) && (chip_id_rf == 12U)) {
		return (XENSIV_DEVICE_BGT60UTR11);
	} else {
		return (XENSIV_DEVICE_UNKNOWN);
	}
}

/**
 * restore_utr11_reset_miso
 */
static int32_t restore_utr11_reset_miso(const xensiv_bgt60trxx_t *dev, bool check_gsr0_errors)
{
	uint32_t sfctl = XENSIV_BGT60TRXX_SFCTL_RESET_UTR11;
	uint32_t chipid, tmp;
	uint8_t gsr0;
	int32_t ret;

	/* The reset-default MISO mode may not be readable by the master. */
	if (!dev->high_speed) {
		sfctl &= (uint32_t) ~XENSIV_BGT60TRXX_REG_SFCTL_MISO_HS_READ_MSK;
	}
	ret = xensiv_bgt60trxx_set_reg(dev, XENSIV_BGT60TRXX_REG_SFCTL, sfctl);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}
	ret = xensiv_bgt60trxx_get_reg_ex(dev, XENSIV_BGT60TRXX_REG_CHIP_ID, &chipid, &gsr0);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}
	if (detect_device_type(chipid) != XENSIV_DEVICE_BGT60UTR11) {
		xensiv_bgt60trxx_platform_diag(dev->iface, XENSIV_BGT60TRXX_DIAG_CHIP_ID, 0U);
		return (XENSIV_BGT60TRXX_STATUS_DEV_ERROR);
	}
	if (((gsr0 & XENSIV_BGT60TRXX_REG_GSR0_MISO_HS_READ_MSK) != 0U) != dev->high_speed) {
		xensiv_bgt60trxx_platform_diag(dev->iface, XENSIV_BGT60TRXX_DIAG_MISO_MODE, 0U);
		return (XENSIV_BGT60TRXX_STATUS_COM_ERROR);
	}
	if (check_gsr0_errors && (gsr0 & XENSIV_BGT60TRXX_SPI_GSR0_ERR_MSK) != 0U) {
		xensiv_bgt60trxx_platform_diag(dev->iface, XENSIV_BGT60TRXX_DIAG_GSR0, gsr0);
		return (XENSIV_BGT60TRXX_STATUS_GSR0_ERROR);
	}
	ret = xensiv_bgt60trxx_get_reg(dev, XENSIV_BGT60TRXX_REG_SFCTL, &tmp);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}
	if ((tmp & XENSIV_BGT60TRXX_SFCTL_RW_MSK_UTR11) != (sfctl & XENSIV_BGT60TRXX_SFCTL_RW_MSK_UTR11)) {
		xensiv_bgt60trxx_platform_diag(dev->iface, XENSIV_BGT60TRXX_DIAG_READBACK, 0U);
		return (XENSIV_BGT60TRXX_STATUS_COM_ERROR);
	}
	return (XENSIV_BGT60TRXX_STATUS_OK);
}

/**
 * xensiv_bgt60trxx_init
 */
int32_t xensiv_bgt60trxx_init(xensiv_bgt60trxx_t *dev, void *iface, bool high_speed)
{
	xensiv_bgt60trxx_platform_assert(dev != NULL);
	xensiv_bgt60trxx_platform_assert(iface != NULL);

	int32_t ret;
	uint32_t chipid;
	uint32_t sfctl;

	dev->type = NULL;
	dev->iface = iface;
	dev->high_speed = high_speed;
	ret = xensiv_bgt60trxx_get_reg(dev, XENSIV_BGT60TRXX_REG_SFCTL, &sfctl);
	if (ret == XENSIV_BGT60TRXX_STATUS_OK) {
		if (high_speed) {
			sfctl |= XENSIV_BGT60TRXX_REG_SFCTL_MISO_HS_READ_MSK;
		} else {
			sfctl &= (uint32_t) ~XENSIV_BGT60TRXX_REG_SFCTL_MISO_HS_READ_MSK;
		}
		ret = xensiv_bgt60trxx_set_reg(dev, XENSIV_BGT60TRXX_REG_SFCTL, sfctl);
	}
	if (ret == XENSIV_BGT60TRXX_STATUS_OK) {
		ret = xensiv_bgt60trxx_get_reg(dev, XENSIV_BGT60TRXX_REG_CHIP_ID, &chipid);
	}
	if (ret == XENSIV_BGT60TRXX_STATUS_OK) {
		xensiv_bgt60trxx_device_t device_type = detect_device_type(chipid);
		if (device_type != XENSIV_DEVICE_UNKNOWN) {
			dev->type = &bgt60trxx_types[device_type];
		} else {
			xensiv_bgt60trxx_platform_diag(dev->iface, XENSIV_BGT60TRXX_DIAG_CHIP_ID, 0U);
			ret = XENSIV_BGT60TRXX_STATUS_DEV_ERROR;
		}
	}
	return (ret);
}

/**
 * xensiv_bgt60trxx_init_utr11_from_reset
 */
int32_t xensiv_bgt60trxx_init_utr11_from_reset(xensiv_bgt60trxx_t *dev, void *iface, bool high_speed)
{
	int32_t ret;

	xensiv_bgt60trxx_platform_assert(dev != NULL);
	xensiv_bgt60trxx_platform_assert(iface != NULL);
	dev->type = NULL;
	dev->iface = iface;
	dev->high_speed = high_speed;
	ret = restore_utr11_reset_miso(dev, true);
	if (ret == XENSIV_BGT60TRXX_STATUS_OK) {
		dev->type = &bgt60trxx_types[XENSIV_DEVICE_BGT60UTR11];
	}
	return (ret);
}

/**
 * check_config_gsr0
 */
static int32_t check_config_gsr0(const xensiv_bgt60trxx_t *dev, uint8_t gsr0)
{
	if ((gsr0 & XENSIV_BGT60TRXX_SPI_GSR0_ERR_MSK) != 0U) {
		xensiv_bgt60trxx_platform_diag(dev->iface, XENSIV_BGT60TRXX_DIAG_GSR0, gsr0);
		return (XENSIV_BGT60TRXX_STATUS_GSR0_ERROR);
	}
	if (((gsr0 & XENSIV_BGT60TRXX_REG_GSR0_MISO_HS_READ_MSK) != 0U) != dev->high_speed) {
		xensiv_bgt60trxx_platform_diag(dev->iface, XENSIV_BGT60TRXX_DIAG_MISO_MODE, 0U);
		return (XENSIV_BGT60TRXX_STATUS_COM_ERROR);
	}
	return (XENSIV_BGT60TRXX_STATUS_OK);
}

/**
 * check_utr11_config
 */
static int32_t check_utr11_config(const xensiv_bgt60trxx_t *dev, uint32_t main, uint32_t sfctl)
{
	uint32_t main_read, sfctl_read, chipid;
	uint8_t gsr0;
	int32_t ret;

	ret = xensiv_bgt60trxx_get_reg_ex(dev, XENSIV_BGT60TRXX_REG_MAIN, &main_read, &gsr0);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}
	ret = check_config_gsr0(dev, gsr0);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}
	ret = xensiv_bgt60trxx_get_reg_ex(dev, XENSIV_BGT60TRXX_REG_SFCTL, &sfctl_read, &gsr0);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}
	ret = check_config_gsr0(dev, gsr0);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}
	ret = xensiv_bgt60trxx_get_reg_ex(dev, XENSIV_BGT60TRXX_REG_CHIP_ID, &chipid, &gsr0);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}
	ret = check_config_gsr0(dev, gsr0);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}
	if (detect_device_type(chipid) != XENSIV_DEVICE_BGT60UTR11) {
		xensiv_bgt60trxx_platform_diag(dev->iface, XENSIV_BGT60TRXX_DIAG_CHIP_ID, 0U);
		return (XENSIV_BGT60TRXX_STATUS_DEV_ERROR);
	}
	if (((main_read ^ main) & XENSIV_BGT60TRXX_MAIN_RW_MSK_UTR11) != 0U ||
	    ((sfctl_read ^ sfctl) & XENSIV_BGT60TRXX_SFCTL_RW_MSK_UTR11) != 0U) {
		xensiv_bgt60trxx_platform_diag(dev->iface, XENSIV_BGT60TRXX_DIAG_READBACK, 0U);
		return (XENSIV_BGT60TRXX_STATUS_COM_ERROR);
	}
	return (XENSIV_BGT60TRXX_STATUS_OK);
}

/**
 * xensiv_bgt60trxx_config
 */
int32_t xensiv_bgt60trxx_config(xensiv_bgt60trxx_t *dev, const uint32_t *regs, uint32_t len)
{
	uint32_t main = XENSIV_BGT60TRXX_MAIN_RESET_UTR11;
	uint32_t sfctl = XENSIV_BGT60TRXX_SFCTL_RESET_UTR11;
	int32_t ret;
	bool utr11;

	xensiv_bgt60trxx_platform_assert(dev != NULL && dev->iface != NULL && dev->type != NULL);
	xensiv_bgt60trxx_platform_assert(regs != NULL);
	xensiv_bgt60trxx_platform_assert(len > 0U);
	utr11 = dev->type->device == XENSIV_DEVICE_BGT60UTR11;
	/* Validate the entire list before changing the sensor state. */
	for (uint32_t i = 0; i < len; i++) {
		uint32_t reg_addr = (regs[i] & XENSIV_BGT60TRXX_SPI_REGADR_MSK) >> XENSIV_BGT60TRXX_SPI_REGADR_POS;
		xensiv_bgt60trxx_platform_assert(reg_addr <= 0x7eU);
		if (utr11) {
			xensiv_bgt60trxx_platform_assert(reg_addr != XENSIV_BGT60TRXX_REG_CHIP_ID &&
				reg_addr != XENSIV_BGT60TRXX_REG_STAT1 &&
				reg_addr != XENSIV_BGT60TRXX_REG_EFUSE1_UTR11 &&
				reg_addr != XENSIV_BGT60TRXX_REG_CHIP_ID0_UTR11 &&
				reg_addr != XENSIV_BGT60TRXX_REG_CHIP_ID1_UTR11 &&
				reg_addr < XENSIV_BGT60TRXX_REG_STAT0_UTR11);
		}
		if (utr11 && (reg_addr == XENSIV_BGT60TRXX_REG_MAIN)) {
			xensiv_bgt60trxx_platform_assert((regs[i] & (XENSIV_BGT60TRXX_MAIN_CMD_MSK |
				XENSIV_BGT60TRXX_MAIN_SPI_BC_MODE_UTR11)) == 0U);
		}
		if (utr11 && (reg_addr == XENSIV_BGT60TRXX_REG_SFCTL)) {
			xensiv_bgt60trxx_platform_assert((regs[i] & XENSIV_BGT60TRXX_REG_SFCTL_PREFIX_EN_MSK) == 0U);
			xensiv_bgt60trxx_platform_assert(
				(regs[i] & XENSIV_BGT60TRXX_REG_SFCTL_FIFO_PD_MODE_UTR11_MSK) !=
				XENSIV_BGT60TRXX_REG_SFCTL_FIFO_PD_MODE_UTR11_MSK);
		}
	}
	if (!dev->high_speed) {
		sfctl &= (uint32_t) ~XENSIV_BGT60TRXX_REG_SFCTL_MISO_HS_READ_MSK;
	}
	ret = xensiv_bgt60trxx_soft_reset(dev, XENSIV_BGT60TRXX_RESET_SW);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}
	for (uint32_t reg_idx = 0; reg_idx < len; ++reg_idx) {
		uint32_t val = regs[reg_idx];
		uint32_t reg_addr = ((val & XENSIV_BGT60TRXX_SPI_REGADR_MSK) >> XENSIV_BGT60TRXX_SPI_REGADR_POS);
		uint32_t reg_data = ((val & XENSIV_BGT60TRXX_SPI_DATA_MSK) >> XENSIV_BGT60TRXX_SPI_DATA_POS);
		if (reg_addr == XENSIV_BGT60TRXX_REG_SFCTL) {
			/* The caller sets the FIFO threshold separately. */
			reg_data &= (uint32_t) ~XENSIV_BGT60TRXX_REG_SFCTL_FIFO_CREF_MSK;
			if (dev->high_speed) {
				reg_data |= (uint32_t) XENSIV_BGT60TRXX_REG_SFCTL_MISO_HS_READ_MSK;
			} else {
				reg_data &= (uint32_t) ~XENSIV_BGT60TRXX_REG_SFCTL_MISO_HS_READ_MSK;
			}
			sfctl = reg_data;
		} else if (reg_addr == XENSIV_BGT60TRXX_REG_MAIN) {
			main = reg_data;
		}
		uint8_t gsr0;
		ret = xensiv_bgt60trxx_set_reg_ex(dev, reg_addr, reg_data, utr11 ? &gsr0 : NULL);
		if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
			return (ret);
		}
		if (utr11) {
			ret = check_config_gsr0(dev, gsr0);
			if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
				return (ret);
			}
		}
	}
	if (utr11) {
		return (check_utr11_config(dev, main, sfctl));
	}
	return (XENSIV_BGT60TRXX_STATUS_OK);
}

/**
 * xensiv_bgt60trxx_set_reg
 */
int32_t xensiv_bgt60trxx_set_reg(const xensiv_bgt60trxx_t *dev, uint32_t reg_addr, uint32_t data)
{
	return (xensiv_bgt60trxx_set_reg_ex(dev, reg_addr, data, NULL));
}

/**
 * xensiv_bgt60trxx_set_reg_ex
 */
int32_t xensiv_bgt60trxx_set_reg_ex(const xensiv_bgt60trxx_t *dev, uint32_t reg_addr, uint32_t data, uint8_t *gsr0)
{
	xensiv_bgt60trxx_platform_assert(dev != NULL && dev->iface != NULL);
	xensiv_bgt60trxx_platform_assert(reg_addr <= 0x7eU);

	uint32_t temp;
	uint32_t response;
	int32_t ret;

	temp = (reg_addr << XENSIV_BGT60TRXX_SPI_REGADR_POS) & XENSIV_BGT60TRXX_SPI_REGADR_MSK;
	temp |= XENSIV_BGT60TRXX_SPI_WR_OP_MSK;
	temp |= (data << XENSIV_BGT60TRXX_SPI_DATA_POS) & XENSIV_BGT60TRXX_SPI_DATA_MSK;
	temp = xensiv_bgt60trxx_platform_word_reverse(temp);
	ret = xensiv_bgt60trxx_platform_spi_transfer(dev->iface, (uint8_t *) &temp,
		gsr0 != NULL ? (uint8_t *) &response : NULL, XENSIV_BGT60TRXX_SPI_REG_XFER_LEN_BYTES);
	if ((ret == XENSIV_BGT60TRXX_STATUS_OK) && (gsr0 != NULL)) {
		*gsr0 = ((uint8_t *) &response)[0];
	}
	return (ret);
}

/**
 * xensiv_bgt60trxx_get_reg
 */
int32_t xensiv_bgt60trxx_get_reg(const xensiv_bgt60trxx_t *dev, uint32_t reg_addr, uint32_t *data)
{
	return (xensiv_bgt60trxx_get_reg_ex(dev, reg_addr, data, NULL));
}

/**
 * xensiv_bgt60trxx_get_reg_ex
 */
int32_t xensiv_bgt60trxx_get_reg_ex(const xensiv_bgt60trxx_t *dev, uint32_t reg_addr, uint32_t *data, uint8_t *gsr0)
{
	xensiv_bgt60trxx_platform_assert(dev != NULL && dev->iface != NULL);
	xensiv_bgt60trxx_platform_assert(data != NULL);
	xensiv_bgt60trxx_platform_assert(reg_addr <= 0x7eU);

	uint32_t temp;
	int32_t ret;

	temp = (reg_addr << XENSIV_BGT60TRXX_SPI_REGADR_POS) & XENSIV_BGT60TRXX_SPI_REGADR_MSK;
	temp = xensiv_bgt60trxx_platform_word_reverse(temp);
	ret = xensiv_bgt60trxx_platform_spi_transfer(dev->iface, (uint8_t *) &temp, (uint8_t *) data,
		XENSIV_BGT60TRXX_SPI_REG_XFER_LEN_BYTES);
	if (ret == XENSIV_BGT60TRXX_STATUS_OK) {
		if (gsr0 != NULL) {
			*gsr0 = ((uint8_t *) data)[0];
		}
		*data = xensiv_bgt60trxx_platform_word_reverse(*data);
		*data &= XENSIV_BGT60TRXX_SPI_DATA_MSK;
	}
	return (ret);
}

/**
 * xensiv_bgt60trxx_get_fifo_size
 */
uint16_t xensiv_bgt60trxx_get_fifo_size(const xensiv_bgt60trxx_t *dev)
{
	xensiv_bgt60trxx_platform_assert(dev != NULL && dev->iface != NULL && dev->type != NULL);
	return (dev->type->fifo_size);
}

/**
 * xensiv_bgt60trxx_get_device
 */
xensiv_bgt60trxx_device_t xensiv_bgt60trxx_get_device(const xensiv_bgt60trxx_t *dev)
{
	xensiv_bgt60trxx_platform_assert(dev != NULL && dev->iface != NULL && dev->type != NULL);
	return (dev->type->device);
}

/**
 * update_sfctl
 */
static int32_t update_sfctl(const xensiv_bgt60trxx_t *dev, uint32_t mask, uint32_t value)
{
	bool utr11 = dev->type->device == XENSIV_DEVICE_BGT60UTR11;
	uint32_t tmp;
	uint8_t gsr0;
	int32_t ret;

	ret = xensiv_bgt60trxx_get_reg_ex(dev, XENSIV_BGT60TRXX_REG_SFCTL, &tmp, utr11 ? &gsr0 : NULL);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}
	if (utr11) {
		ret = check_config_gsr0(dev, gsr0);
		if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
			return (ret);
		}
	}
	tmp = (tmp & ~mask) | (value & mask);
	ret = xensiv_bgt60trxx_set_reg_ex(dev, XENSIV_BGT60TRXX_REG_SFCTL, tmp, utr11 ? &gsr0 : NULL);
	if ((ret != XENSIV_BGT60TRXX_STATUS_OK) || !utr11) {
		return (ret);
	}
	ret = check_config_gsr0(dev, gsr0);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}
	/* The next transaction reports GSR0 errors from the write. */
	ret = xensiv_bgt60trxx_get_reg_ex(dev, XENSIV_BGT60TRXX_REG_SFCTL, &tmp, &gsr0);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}
	ret = check_config_gsr0(dev, gsr0);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}
	if ((tmp & mask) != (value & mask)) {
		xensiv_bgt60trxx_platform_diag(dev->iface, XENSIV_BGT60TRXX_DIAG_READBACK, 0U);
		return (XENSIV_BGT60TRXX_STATUS_COM_ERROR);
	}
	return (XENSIV_BGT60TRXX_STATUS_OK);
}

/**
 * xensiv_bgt60trxx_set_fifo_limit
 */
int32_t xensiv_bgt60trxx_set_fifo_limit(const xensiv_bgt60trxx_t *dev, uint32_t num_samples)
{
	xensiv_bgt60trxx_platform_assert(dev != NULL && dev->iface != NULL && dev->type != NULL);
	xensiv_bgt60trxx_platform_assert(num_samples > 0U);
	xensiv_bgt60trxx_platform_assert((num_samples % XENSIV_BGT60TRXX_NUM_SAMPLES_FIFO_WORD) == 0U);
	xensiv_bgt60trxx_platform_assert((num_samples / XENSIV_BGT60TRXX_NUM_SAMPLES_FIFO_WORD) <=
		dev->type->fifo_size);

	uint32_t value = ((num_samples / XENSIV_BGT60TRXX_NUM_SAMPLES_FIFO_WORD) - 1U) <<
		XENSIV_BGT60TRXX_REG_SFCTL_FIFO_CREF_POS;
	return (update_sfctl(dev, XENSIV_BGT60TRXX_REG_SFCTL_FIFO_CREF_MSK, value));
}

/**
 * xensiv_bgt60trxx_get_fifo_data
 */
int32_t xensiv_bgt60trxx_get_fifo_data(const xensiv_bgt60trxx_t *dev, uint16_t *data, uint32_t num_samples)
{
	xensiv_bgt60trxx_platform_assert(dev != NULL && dev->iface != NULL && dev->type != NULL);
	xensiv_bgt60trxx_platform_assert(data != NULL);
	xensiv_bgt60trxx_platform_assert(num_samples > 0U);
	xensiv_bgt60trxx_platform_assert((num_samples % XENSIV_BGT60TRXX_NUM_SAMPLES_FIFO_WORD) == 0U);
	xensiv_bgt60trxx_platform_assert((num_samples / XENSIV_BGT60TRXX_NUM_SAMPLES_FIFO_WORD) <=
		dev->type->fifo_size);

	uint32_t reg_addr;
	int32_t ret;

	/* Use unbounded FIFO bursts (NBURSTS=0); bounded mode failed on UTR11 hardware. */
	reg_addr = XENSIV_BGT60TRXX_SPI_BURST_MODE_CMD |
		(dev->type->fifo_addr << XENSIV_BGT60TRXX_SPI_BURST_MODE_SADR_POS);
	reg_addr = xensiv_bgt60trxx_platform_word_reverse(reg_addr);
	ret = xensiv_bgt60trxx_platform_spi_fifo_read(dev->iface, &reg_addr, data, num_samples);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}
	/* The platform FIFO read returns GSR0 in the low bits of reg_addr. */
	if ((reg_addr & XENSIV_BGT60TRXX_SPI_GSR0_ERR_MSK) != 0U) {
		xensiv_bgt60trxx_platform_diag(dev->iface, XENSIV_BGT60TRXX_DIAG_GSR0, (uint8_t) reg_addr);
		return (XENSIV_BGT60TRXX_STATUS_GSR0_ERROR);
	}

	/* Errors from the burst itself are reported in GSR0 of the next transaction. */
	uint32_t chip_id;
	uint8_t gsr0;
	ret = xensiv_bgt60trxx_get_reg_ex(dev, XENSIV_BGT60TRXX_REG_CHIP_ID, &chip_id, &gsr0);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}
	if ((gsr0 & XENSIV_BGT60TRXX_SPI_GSR0_ERR_MSK) != 0U) {
		xensiv_bgt60trxx_platform_diag(dev->iface, XENSIV_BGT60TRXX_DIAG_GSR0, gsr0);
		return (XENSIV_BGT60TRXX_STATUS_GSR0_ERROR);
	}
	if (detect_device_type(chip_id) != dev->type->device) {
		xensiv_bgt60trxx_platform_diag(dev->iface, XENSIV_BGT60TRXX_DIAG_CHIP_ID, 0U);
		return (XENSIV_BGT60TRXX_STATUS_DEV_ERROR);
	}
	if (dev->type->device == XENSIV_DEVICE_BGT60UTR11) {
		if ((((reg_addr & XENSIV_BGT60TRXX_REG_GSR0_MISO_HS_READ_MSK) != 0U) != dev->high_speed) ||
		    (((gsr0 & XENSIV_BGT60TRXX_REG_GSR0_MISO_HS_READ_MSK) != 0U) != dev->high_speed)) {
			xensiv_bgt60trxx_platform_diag(dev->iface, XENSIV_BGT60TRXX_DIAG_MISO_MODE, 0U);
			return (XENSIV_BGT60TRXX_STATUS_COM_ERROR);
		}
	}
	return (XENSIV_BGT60TRXX_STATUS_OK);
}

/**
 * xensiv_bgt60trxx_get_fifo_status
 */
int32_t xensiv_bgt60trxx_get_fifo_status(const xensiv_bgt60trxx_t *dev, uint32_t *status)
{
	xensiv_bgt60trxx_platform_assert(dev != NULL && dev->iface != NULL && dev->type != NULL);
	xensiv_bgt60trxx_platform_assert(status != NULL);

	int32_t ret = xensiv_bgt60trxx_get_reg(dev, dev->type->fstat_addr, status);

	if (ret == XENSIV_BGT60TRXX_STATUS_OK) {
		*status &= (uint32_t) ~XENSIV_BGT60TRXX_REG_FSTAT_FILL_STATUS_MSK;
	}
	return (ret);
}

/**
 * xensiv_bgt60trxx_start_frame
 */
int32_t xensiv_bgt60trxx_start_frame(const xensiv_bgt60trxx_t *dev, bool start)
{
	xensiv_bgt60trxx_platform_assert(dev != NULL && dev->iface != NULL && dev->type != NULL);

	int32_t ret;

	if (start) {
		uint32_t tmp;
		ret = xensiv_bgt60trxx_get_reg(dev, XENSIV_BGT60TRXX_REG_MAIN, &tmp);
		if (ret == XENSIV_BGT60TRXX_STATUS_OK) {
			tmp &= (uint32_t) ~XENSIV_BGT60TRXX_MAIN_CMD_MSK;
			tmp |= XENSIV_BGT60TRXX_REG_MAIN_FRAME_START_MSK;
			ret = xensiv_bgt60trxx_set_reg(dev, XENSIV_BGT60TRXX_REG_MAIN, tmp);
		}
	} else {
		ret = xensiv_bgt60trxx_soft_reset(dev, XENSIV_BGT60TRXX_RESET_FSM);
	}
	return (ret);
}

/**
 * check_utr11_reset_state
 */
static int32_t check_utr11_reset_state(const xensiv_bgt60trxx_t *dev, xensiv_bgt60trxx_reset_t reset_type,
				       bool *ready)
{
	uint32_t tmp, pm;
	uint8_t gsr0;
	int32_t ret;

	*ready = false;
	ret = xensiv_bgt60trxx_get_reg_ex(dev, XENSIV_BGT60TRXX_REG_CHIP_ID, &tmp, &gsr0);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}
	if (detect_device_type(tmp) != XENSIV_DEVICE_BGT60UTR11) {
		xensiv_bgt60trxx_platform_diag(dev->iface, XENSIV_BGT60TRXX_DIAG_CHIP_ID, 0U);
		return (XENSIV_BGT60TRXX_STATUS_DEV_ERROR);
	}
	if (((gsr0 & XENSIV_BGT60TRXX_REG_GSR0_MISO_HS_READ_MSK) != 0U) != dev->high_speed) {
		xensiv_bgt60trxx_platform_diag(dev->iface, XENSIV_BGT60TRXX_DIAG_MISO_MODE, 0U);
		return (XENSIV_BGT60TRXX_STATUS_COM_ERROR);
	}
	if (reset_type == XENSIV_BGT60TRXX_RESET_SW) {
		ret = xensiv_bgt60trxx_get_reg(dev, XENSIV_BGT60TRXX_REG_MAIN, &tmp);
		if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
			return (ret);
		}
		if ((tmp & XENSIV_BGT60TRXX_MAIN_RW_MSK_UTR11) !=
		    (XENSIV_BGT60TRXX_MAIN_RESET_UTR11 & XENSIV_BGT60TRXX_MAIN_RW_MSK_UTR11)) {
			return (XENSIV_BGT60TRXX_STATUS_OK);
		}
	}
	ret = xensiv_bgt60trxx_get_reg(dev, XENSIV_BGT60TRXX_REG_STAT0_UTR11, &tmp);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}
	pm = (tmp & XENSIV_BGT60TRXX_REG_STAT0_PM_MSK) >> XENSIV_BGT60TRXX_REG_STAT0_PM_POS;
	if ((pm != XENSIV_BGT60TRXX_STAT0_PM_DS_RESET) && (pm != XENSIV_BGT60TRXX_STAT0_PM_DS)) {
		return (XENSIV_BGT60TRXX_STATUS_OK);
	}
	if (reset_type != XENSIV_BGT60TRXX_RESET_FSM) {
		uint32_t mask = reset_type == XENSIV_BGT60TRXX_RESET_SW ? XENSIV_BGT60TRXX_FSTAT_SW_RESET_MSK :
			XENSIV_BGT60TRXX_FSTAT_FIFO_RESET_MSK;
		ret = xensiv_bgt60trxx_get_reg(dev, XENSIV_BGT60TRXX_REG_FSTAT_UTR11, &tmp);
		if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
			return (ret);
		}
		if ((tmp & mask) != XENSIV_BGT60TRXX_REG_FSTAT_EMPTY_MSK) {
			return (XENSIV_BGT60TRXX_STATUS_OK);
		}
	}
	*ready = true;
	return (XENSIV_BGT60TRXX_STATUS_OK);
}

/**
 * xensiv_bgt60trxx_soft_reset
 */
int32_t xensiv_bgt60trxx_soft_reset(const xensiv_bgt60trxx_t *dev, xensiv_bgt60trxx_reset_t reset_type)
{
	xensiv_bgt60trxx_platform_assert(dev != NULL && dev->iface != NULL && dev->type != NULL);
	xensiv_bgt60trxx_platform_assert((reset_type == XENSIV_BGT60TRXX_RESET_SW) ||
		(reset_type == XENSIV_BGT60TRXX_RESET_FSM) || (reset_type == XENSIV_BGT60TRXX_RESET_FIFO));

	uint32_t tmp;
	int32_t ret;
	uint32_t timeout;

	ret = xensiv_bgt60trxx_get_reg(dev, XENSIV_BGT60TRXX_REG_MAIN, &tmp);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}
	tmp &= (uint32_t) ~XENSIV_BGT60TRXX_MAIN_CMD_MSK;
	tmp |= (uint32_t) reset_type;
	ret = xensiv_bgt60trxx_set_reg(dev, XENSIV_BGT60TRXX_REG_MAIN, tmp);
	if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
		return (ret);
	}

	timeout = XENSIV_BGT60TRXX_RESET_WAIT_TIMEOUT;
	xensiv_bgt60trxx_platform_delay(XENSIV_BGT60TRXX_RESET_POLL_DELAY_MS);
	/* SW reset restores UTR11 HS MISO. Restore the selected mode before polling. */
	if ((timeout > 0U) && (reset_type == XENSIV_BGT60TRXX_RESET_SW) &&
	    (dev->type->device == XENSIV_DEVICE_BGT60UTR11)) {
		ret = restore_utr11_reset_miso(dev, false);
		if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
			return (ret);
		}
	}
	while (timeout > 0U) {
		bool ready = false;
		if (dev->type->device == XENSIV_DEVICE_BGT60UTR11) {
			ret = check_utr11_reset_state(dev, reset_type, &ready);
		} else {
			ret = xensiv_bgt60trxx_get_reg(dev, XENSIV_BGT60TRXX_REG_MAIN, &tmp);
			if (ret == XENSIV_BGT60TRXX_STATUS_OK) {
				ready = (tmp & (uint32_t) reset_type) == 0U;
			}
		}
		if (ret != XENSIV_BGT60TRXX_STATUS_OK) {
			return (ret);
		}
		if (ready) {
			xensiv_bgt60trxx_platform_delay(XENSIV_BGT60TRXX_SOFT_RESET_DELAY_MS);
			return (XENSIV_BGT60TRXX_STATUS_OK);
		}
		--timeout;
		if (timeout > 0U) {
			xensiv_bgt60trxx_platform_delay(XENSIV_BGT60TRXX_RESET_POLL_DELAY_MS);
		}
	}
	xensiv_bgt60trxx_platform_diag(dev->iface, XENSIV_BGT60TRXX_DIAG_SOFT_RESET_TIMEOUT, 0U);
	return (XENSIV_BGT60TRXX_STATUS_TIMEOUT_ERROR);
}

/**
 * xensiv_bgt60trxx_enable_data_test_mode
 */
int32_t xensiv_bgt60trxx_enable_data_test_mode(const xensiv_bgt60trxx_t *dev, bool enable)
{
	xensiv_bgt60trxx_platform_assert(dev != NULL && dev->iface != NULL && dev->type != NULL);

	return (update_sfctl(dev, XENSIV_BGT60TRXX_REG_SFCTL_LFSR_EN_MSK,
		enable ? XENSIV_BGT60TRXX_REG_SFCTL_LFSR_EN_MSK : 0U));
}

/**
 * xensiv_bgt60trxx_hard_reset
 */
void xensiv_bgt60trxx_hard_reset(const xensiv_bgt60trxx_t *dev)
{
	xensiv_bgt60trxx_platform_assert(dev != NULL);
	xensiv_bgt60trxx_platform_assert(dev->iface != NULL);

	xensiv_bgt60trxx_platform_rst_set(dev->iface, true);
	xensiv_bgt60trxx_platform_delay(1U);
	xensiv_bgt60trxx_platform_rst_set(dev->iface, false);
	xensiv_bgt60trxx_platform_delay(1U);
	xensiv_bgt60trxx_platform_rst_set(dev->iface, true);
	xensiv_bgt60trxx_platform_delay(1U);
}

/**
 * xensiv_bgt60trxx_get_next_test_word
 */
uint16_t xensiv_bgt60trxx_get_next_test_word(uint16_t cur_test_word)
{
	uint32_t word = cur_test_word;
	uint16_t next_value = (uint16_t) ((word >> 1) |
		(((word << 11) ^ (word << 10) ^ (word << 9) ^ (word << 3)) & 0x0800U));

	return (next_value);
}
