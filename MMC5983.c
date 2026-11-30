/*
 * MMC5983.c - MMC5983MA magnetometer driver, SPI, STM32 HAL
 *
 * Based on the driver by Nathan Netzel (MIT).
 * SPDX-License-Identifier: MIT
 *
 * WHAT THIS FILE IS
 * -----------------
 * The implementation of the driver. It is organised in sections:
 *   1. Low level SPI        - chip select, raw register read/write
 *   2. Setup                - ID check, reset, bandwidth, Init
 *   3. Continuous / INT     - continuous mode and interrupt settings
 *   4. Status               - reading/clearing flags, waiting for "done"
 *   5. Measurements         - magnetic field, SET/RESET, temperature, conversion
 *   6. Self-test            - checks the sensor responds to a known field
 */

#include "MMC5983.h"
#include <math.h>     /* sqrtf for the field magnitude */
#include <string.h>   /* memcpy for copying received bytes */

/* =====================================================================
 * Low level SPI
 * ===================================================================== */

/* CS is active low: pulling it low tells the sensor "you are being addressed". */
void enableCS_MMC5983(GPIO_TypeDef *port, uint16_t pin)
{
	HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
}

/* Pulling CS high ends the transaction and releases the bus. */
void disableCS_MMC5983(GPIO_TypeDef *port, uint16_t pin)
{
	HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
}

/* Sanity check: the handle and its pointers must be filled in before any
 * SPI traffic. Prevents a crash from an uninitialised handle. */
static bool bus_valid(const MMC5983_HW_InitTypeDef *h)
{
	return h != NULL && h->SPIhandler != NULL &&
	       h->CS_GPIOport != NULL && h->CS_GPIOpin != 0u;
}

/* True if the sensor is currently in continuous measurement mode. Used to
 * block one-shot operations, which would conflict with it. */
static bool continuous(const MMC5983_HW_InitTypeDef *h)
{
	return (h->INT_CTRL_2_Reg & MMC_MEASUREMODE) != 0u &&
	       (h->INT_CTRL_2_Reg & MMC_C2_ODR_MASK) != MMC_ODR_OFF;
}

/* Read len (1..7) bytes starting at reg in one CS-low transaction. */
static MMC5983_Error_TypeDef spi_read(MMC5983_HW_InitTypeDef *h, uint8_t reg,
                                      uint8_t *buf, uint8_t len)
{
	uint8_t tx[8] = {0};   /* bytes we send: address byte, then dummy zeros */
	uint8_t rx[8] = {0};   /* bytes we receive during the same clocks */
	HAL_StatusTypeDef st;

	/* Reject bad arguments: NULL pointers, address above 6 bits, bad length. */
	if (!bus_valid(h) || buf == NULL || reg > 0x3Fu || len == 0u || len > 7u) {
		return MMC_PARAM_ERROR;
	}
	/* First byte = read flag (bit 7) + register address. */
	tx[0] = (uint8_t)(MMC_Read_Command | (reg & 0x3Fu));

	/* Select the chip, clock out the address and clock in the data in one
	 * continuous transfer, then deselect. Full duplex: every byte sent
	 * produces one byte received. */
	enableCS_MMC5983(h->CS_GPIOport, h->CS_GPIOpin);
	st = HAL_SPI_TransmitReceive(h->SPIhandler, tx, rx, (uint16_t)(len + 1u), h->SPI_Timeout);
	disableCS_MMC5983(h->CS_GPIOport, h->CS_GPIOpin);

	if (st != HAL_OK) {
		return MMC_HAL_ERROR;
	}
	memcpy(buf, &rx[1], len);   /* rx[0] is clocked in during the address byte */
	return MMC_NO_ERROR;
}

/* Read one register: a one-byte spi_read. */
MMC5983_Error_TypeDef MMC5983_SingleRegister_Read(MMC5983_HW_InitTypeDef *h, uint8_t reg, uint8_t *pData)
{
	return spi_read(h, reg, pData, 1u);
}

/* Write one register. Also keeps the shadow copies of the write-only control
 * registers up to date, so the driver always knows what the chip contains. */
MMC5983_Error_TypeDef MMC5983_SingleRegister_Write(MMC5983_HW_InitTypeDef *h, uint8_t reg, uint8_t data)
{
	uint8_t tx[2];
	HAL_StatusTypeDef st;

	if (!bus_valid(h) || reg > 0x3Fu) return MMC_PARAM_ERROR;
	tx[0] = (uint8_t)(MMC_Write_command | (reg & 0x3Fu));   /* address, write flag clear */
	tx[1] = data;                                            /* value to store */

	/* Two bytes in one CS-low transaction: address, then data. */
	enableCS_MMC5983(h->CS_GPIOport, h->CS_GPIOpin);
	st = HAL_SPI_Transmit(h->SPIhandler, tx, 2u, h->SPI_Timeout);
	disableCS_MMC5983(h->CS_GPIOport, h->CS_GPIOpin);

	if (st != HAL_OK) return MMC_HAL_ERROR;

	/* Record only persistent settings after a successful transfer. This also
	 * covers callers using the public single-register write function. */
	switch (reg) {
	case MMC_INTERNAL_CONTROL_0:
		/* Keep only the bits that stay set; triggers/pulses clear themselves. */
		h->INT_CTRL_0_Reg = data & MMC_C0_PERSISTENT_MASK;
		break;
	case MMC_INTERNAL_CONTROL_1:
		if (data & MMC5983_SW_Reset_Mask) {
			/* A reset wipes every control register in the chip, so wait for
			 * it to come back up and zero all four shadow copies. */
			HAL_Delay(15);
			h->INT_CTRL_0_Reg = 0u;
			h->INT_CTRL_1_Reg = 0u;
			h->INT_CTRL_2_Reg = 0u;
			h->INT_CTRL_3_Reg = 0u;
		} else {
			h->INT_CTRL_1_Reg = data;
		}
		break;
	case MMC_INTERNAL_CONTROL_2: h->INT_CTRL_2_Reg = data; break;
	case MMC_INTERNAL_CONTROL_3: h->INT_CTRL_3_Reg = data; break;
	default: break;   /* other registers (e.g. status) are not shadowed */
	}
	return MMC_NO_ERROR;
}

/* =====================================================================
 * Setup
 * ===================================================================== */

/* Read the ID register and check it equals 0x30. This is the quickest way to
 * confirm the wiring and SPI settings are correct. */
MMC5983_Error_TypeDef MMC5983_ID_Verify(MMC5983_HW_InitTypeDef *h)
{
	uint8_t id = 0;
	MMC5983_Error_TypeDef err = MMC5983_SingleRegister_Read(h, MMC_ID_REG, &id);

	if (err != MMC_NO_ERROR) {
		return err;   /* the SPI read itself failed */
	}
	return (id == MMC_DEVICE_ID) ? MMC_NO_ERROR : MMC_ID_VERIFY_ERROR;
}

/* Reset the chip. The write function handles the wait and shadow cleanup. */
MMC5983_Error_TypeDef MMC5983_SW_Reset(MMC5983_HW_InitTypeDef *h)
{
	return MMC5983_SingleRegister_Write(h, MMC_INTERNAL_CONTROL_1, MMC5983_SW_Reset_Mask);
}

/* Change the bandwidth without disturbing the other bits of Control 1. */
MMC5983_Error_TypeDef MMC5983_Set_Bandwidth(MMC5983_HW_InitTypeDef *h, uint8_t bw)
{
	if (!bus_valid(h) || bw > MMC_BW_0800) {
		return MMC_PARAM_ERROR;
	}
	/* Clear the old two BW bits, then OR in the new value. */
	uint8_t next = (uint8_t)((h->INT_CTRL_1_Reg & ~MMC_C1_BW_MASK) | bw);
	return MMC5983_SingleRegister_Write(h, MMC_INTERNAL_CONTROL_1, next);
}

/* Turn on automatic SET/RESET (offset cancellation done by the chip itself). */
MMC5983_Error_TypeDef MMC5983_Enable_Auto_Set_Reset(MMC5983_HW_InitTypeDef *h)
{
	if (!bus_valid(h)) return MMC_PARAM_ERROR;
	return MMC5983_SingleRegister_Write(h, MMC_INTERNAL_CONTROL_0,
	                                    (uint8_t)(h->INT_CTRL_0_Reg | MMC_AUTO_SET_RESET_ENABLE));
}

/* Turn automatic SET/RESET off (needed for manual SET/RESET sequences). */
MMC5983_Error_TypeDef MMC5983_Disable_Auto_Set_Reset(MMC5983_HW_InitTypeDef *h)
{
	if (!bus_valid(h)) return MMC_PARAM_ERROR;
	return MMC5983_SingleRegister_Write(h, MMC_INTERNAL_CONTROL_0,
	                                    (uint8_t)(h->INT_CTRL_0_Reg & ~MMC_AUTO_SET_RESET_ENABLE));
}

/* One-call startup: validate, check SPI config, reset, configure. */
MMC5983_Error_TypeDef MMC5983_Init(MMC5983_HW_InitTypeDef *h, SPI_HandleTypeDef *hspi,
                                   GPIO_TypeDef *cs_port, uint16_t cs_pin, uint8_t bw)
{
	MMC5983_Error_TypeDef err;

	/* Arguments must be non-NULL, CS must be exactly one pin (a power of two),
	 * and the bandwidth must be valid. */
	if (!h || !hspi || !cs_port || cs_pin == 0u ||
	    (cs_pin & (cs_pin - 1u)) != 0u || bw > MMC_BW_0800) return MMC_PARAM_ERROR;

	/* Refuse to continue if CubeMX configured SPI differently from what this
	 * driver expects: master, 8-bit, MSB first, clock idle high with second
	 * edge sampling (mode 3), and software-controlled chip select. */
	if (hspi->Init.Mode != SPI_MODE_MASTER || hspi->Init.Direction != SPI_DIRECTION_2LINES ||
	    hspi->Init.DataSize != SPI_DATASIZE_8BIT || hspi->Init.FirstBit != SPI_FIRSTBIT_MSB ||
	    hspi->Init.CLKPolarity != SPI_POLARITY_HIGH || hspi->Init.CLKPhase != SPI_PHASE_2EDGE ||
	    hspi->Init.NSS != SPI_NSS_SOFT) {
		return MMC_SPI_CONFIG_ERROR;
	}

	/* Fill in the handle and start with all shadow registers at zero. */
	h->SPIhandler     = hspi;
	h->CS_GPIOport    = cs_port;
	h->CS_GPIOpin     = cs_pin;
	h->SPI_Timeout    = MMC_Timeout;
	h->INT_CTRL_0_Reg = 0;
	h->INT_CTRL_1_Reg = 0;
	h->INT_CTRL_2_Reg = 0;
	h->INT_CTRL_3_Reg = 0;

	disableCS_MMC5983(cs_port, cs_pin);   /* make sure the chip is deselected */
	HAL_Delay(10);   /* power-up time */

	/* Is the chip there and answering with the right ID? */
	err = MMC5983_ID_Verify(h);
	if (err != MMC_NO_ERROR) return err;

	/* Put it into a known default state. */
	err = MMC5983_SW_Reset(h);
	if (err != MMC_NO_ERROR) return err;

	/* Device must answer again after reset */
	err = MMC5983_ID_Verify(h);
	if (err != MMC_NO_ERROR) return err;

	/* Apply the requested bandwidth. */
	err = MMC5983_Set_Bandwidth(h, bw);
	if (err != MMC_NO_ERROR) return err;

	/* Let the chip cancel its own offset around each measurement. */
	err = MMC5983_Enable_Auto_Set_Reset(h);
	if (err != MMC_NO_ERROR) return err;

	/* Clear any stale "measurement done" flags. */
	return MMC5983_Clear_Status(h);
}

/* =====================================================================
 * Continuous mode / interrupt
 * ===================================================================== */

/* Set the continuous-mode data rate (the low 3 bits of Control 2). */
MMC5983_Error_TypeDef MMC5983_Set_Output_DataRate(MMC5983_HW_InitTypeDef *h, uint8_t odr)
{
	if (!bus_valid(h) || odr > MMC_ODR_1000) {
		return MMC_PARAM_ERROR;
	}
	uint8_t next = (uint8_t)((h->INT_CTRL_2_Reg & ~MMC_C2_ODR_MASK) | odr);
	return MMC5983_SingleRegister_Write(h, MMC_INTERNAL_CONTROL_2, next);
}

/* Choose how often the chip fires a periodic SET pulse, and enable that
 * feature. set_rate must be one of the MMC_SET_* values. */
MMC5983_Error_TypeDef MMC5983_Set_Operation_Rate(MMC5983_HW_InitTypeDef *h, uint8_t set_rate)
{
	if (!bus_valid(h) || (set_rate & ~MMC_C2_PRD_MASK) != 0u) return MMC_PARAM_ERROR;
	uint8_t next = (uint8_t)((h->INT_CTRL_2_Reg & ~MMC_C2_PRD_MASK) | set_rate | MMC_SET_ENABLE);
	return MMC5983_SingleRegister_Write(h, MMC_INTERNAL_CONTROL_2, next);
}

/* Set the data rate first, then call this to start continuous mode. */
MMC5983_Error_TypeDef MMC5983_Set_Continuous_Measurement(MMC5983_HW_InitTypeDef *h)
{
	if (!bus_valid(h)) return MMC_PARAM_ERROR;
	/* Refuse if no data rate has been chosen: the mode would do nothing. */
	if ((h->INT_CTRL_2_Reg & MMC_C2_ODR_MASK) == 0u) return MMC_STATE_ERROR;
	return MMC5983_SingleRegister_Write(h, MMC_INTERNAL_CONTROL_2,
	                                    (uint8_t)(h->INT_CTRL_2_Reg | MMC_MEASUREMODE));
}

/* Leave continuous mode (clear the enable bit). */
MMC5983_Error_TypeDef MMC5983_Stop_Continuous_Measurement(MMC5983_HW_InitTypeDef *h)
{
	if (!bus_valid(h)) return MMC_PARAM_ERROR;
	return MMC5983_SingleRegister_Write(h, MMC_INTERNAL_CONTROL_2,
	                                    (uint8_t)(h->INT_CTRL_2_Reg & ~MMC_MEASUREMODE));
}

/* Make the INT pin go high whenever a measurement finishes. */
MMC5983_Error_TypeDef MMC5983_Set_Interrupt_Measurement(MMC5983_HW_InitTypeDef *h)
{
	if (!bus_valid(h)) return MMC_PARAM_ERROR;
	return MMC5983_SingleRegister_Write(h, MMC_INTERNAL_CONTROL_0,
	                                    (uint8_t)(h->INT_CTRL_0_Reg | MMC_INT_DATA_READY));
}

/* =====================================================================
 * Status
 * ===================================================================== */

/* Read the status register (measurement-done flags, etc.). */
MMC5983_Error_TypeDef MMC5983_Status_Read(MMC5983_HW_InitTypeDef *h, uint8_t *status)
{
	return MMC5983_SingleRegister_Read(h, MMC_STATUS, status);
}

/* Meas_M_Done / Meas_T_Done are write-1-to-clear. Reading data does NOT clear them. */
MMC5983_Error_TypeDef MMC5983_Clear_Status(MMC5983_HW_InitTypeDef *h)
{
	return MMC5983_SingleRegister_Write(h, MMC_STATUS,
	                                    MMC_STATUS_MEAS_M_DONE | MMC_STATUS_MEAS_T_DONE);
}

/* Poll the status register until any bit in mask is set, or give up after
 * MMC_MEAS_TIMEOUT_MS milliseconds. */
static MMC5983_Error_TypeDef wait_status(MMC5983_HW_InitTypeDef *h, uint8_t mask)
{
	uint32_t t0 = HAL_GetTick();   /* start time in ms */
	uint8_t s = 0;
	MMC5983_Error_TypeDef err;

	do {
		err = MMC5983_Status_Read(h, &s);
		if (err != MMC_NO_ERROR) return err;   /* SPI problem */
		if (s & mask) return MMC_NO_ERROR;     /* the awaited flag is set */
	} while ((HAL_GetTick() - t0) < MMC_MEAS_TIMEOUT_MS);

	return MMC_TIMEOUT;
}

/* =====================================================================
 * Measurements
 * ===================================================================== */

/* Reads X0 X1 Y0 Y1 Z0 Z1 XYZ2 and assembles the 18-bit values (unsigned). */
MMC5983_Error_TypeDef MMC5983_Data_Read(MMC5983_HW_InitTypeDef *h, MMC5983_Data_TypeDef *d)
{
	uint8_t b[7];   /* the 7 raw bytes: b[0..5] = high/mid bytes, b[6] = shared low bits */
	if (!d) return MMC_PARAM_ERROR;
	MMC5983_Error_TypeDef err = spi_read(h, MMC_DATA_ADDRESS_INIT, b, 7u);

	if (err != MMC_NO_ERROR) {
		return err;
	}
	/* Each axis is 18 bits: 8 high bits (<<10), 8 middle bits (<<2) and the
	 * 2 lowest bits from byte 6. X uses bits 7:6, Y bits 5:4, Z bits 3:2. */
	d->x = ((uint32_t)b[0] << 10) | ((uint32_t)b[1] << 2) | (uint32_t)((b[6] >> 6) & 0x03u);
	d->y = ((uint32_t)b[2] << 10) | ((uint32_t)b[3] << 2) | (uint32_t)((b[6] >> 4) & 0x03u);
	d->z = ((uint32_t)b[4] << 10) | ((uint32_t)b[5] << 2) | (uint32_t)((b[6] >> 2) & 0x03u);
	return MMC_NO_ERROR;
}

/* A new command starts a new conversion. Clear only its previous interrupt. */
static MMC5983_Error_TypeDef trigger_and_wait(MMC5983_HW_InitTypeDef *h,
                                              uint8_t command, uint8_t done)
{
	/* One-shot commands conflict with continuous mode. */
	if (continuous(h)) return MMC_STATE_ERROR;
	/* Clear the old done flag, or the wait below would finish instantly. */
	MMC5983_Error_TypeDef err = MMC5983_SingleRegister_Write(h, MMC_STATUS, done);
	if (err != MMC_NO_ERROR) return err;
	/* Write Control 0 with the persistent bits plus the trigger bit. */
	err = MMC5983_SingleRegister_Write(h, MMC_INTERNAL_CONTROL_0, h->INT_CTRL_0_Reg | command);
	if (err != MMC_NO_ERROR) return err;
	/* Wait for the chip to report completion. */
	return wait_status(h, done);
}

/* Trigger one magnetic measurement, wait for it, read the result. */
MMC5983_Error_TypeDef MMC5983_Measure(MMC5983_HW_InitTypeDef *h, MMC5983_Data_TypeDef *d)
{
	if (!bus_valid(h) || !d) return MMC_PARAM_ERROR;
	MMC5983_Error_TypeDef err = trigger_and_wait(h, MMC_C0_TM_M, MMC_STATUS_MEAS_M_DONE);
	if (err != MMC_NO_ERROR) return err;
	return MMC5983_Data_Read(h, d);
}

/* Fire one SET (set == true) or RESET pulse through the on-chip coil. This
 * re-magnetises the sensing element in a known direction. */
MMC5983_Error_TypeDef MMC5983_Set_Reset_Pulse(MMC5983_HW_InitTypeDef *h, bool set)
{
	if (!bus_valid(h)) return MMC_PARAM_ERROR;
	if (continuous(h)) return MMC_STATE_ERROR;
	MMC5983_Error_TypeDef err = MMC5983_SingleRegister_Write(h, MMC_INTERNAL_CONTROL_0, (uint8_t)(h->INT_CTRL_0_Reg |
	                                            (set ? MMC_C0_SET : MMC_C0_RESET)));
	if (err == MMC_NO_ERROR) {
		HAL_Delay(1);   /* coil recharge, >= 500 us before the next measurement */
	}
	return err;
}

/* Offset-free measurement. A SET or RESET pulse reverses the magnetisation of
 * the sensing element, which flips the sign of the sensor's response to an
 * external field, while the sensor's own offset stays the same. So:
 *   reading after SET   =  field + offset
 *   reading after RESET = -field + offset
 * and (SET - RESET) / 2 leaves only the field; the offset cancels. */
MMC5983_Error_TypeDef MMC5983_Measure_SetReset(MMC5983_HW_InitTypeDef *h, MMC5983_Field_TypeDef *f)
{
	MMC5983_Data_TypeDef a, b;   /* a = after SET, b = after RESET */
	MMC5983_Error_TypeDef err, restore;
	float cx, cy, cz;

	if (!bus_valid(h) || !f) return MMC_PARAM_ERROR;
	if (continuous(h)) return MMC_STATE_ERROR;
	const uint8_t saved = h->INT_CTRL_0_Reg;   /* remember settings to restore later */
	/* Auto SET/RESET must be off, since we do the pulses by hand. */
	err = MMC5983_Disable_Auto_Set_Reset(h);
	if (err == MMC_NO_ERROR) err = MMC5983_Set_Reset_Pulse(h, true);    /* SET */
	if (err == MMC_NO_ERROR) err = MMC5983_Measure(h, &a);              /* measure */
	if (err == MMC_NO_ERROR) err = MMC5983_Set_Reset_Pulse(h, false);   /* RESET */
	if (err == MMC_NO_ERROR) err = MMC5983_Measure(h, &b);              /* measure */

	/* End in SET polarity and restore the previous persistent CTRL0 bits,
	 * including Auto_SR_en, even after a failed acquisition. */
	restore = MMC5983_SingleRegister_Write(h, MMC_INTERNAL_CONTROL_0, saved | MMC_C0_SET);
	if (restore != MMC_NO_ERROR) return restore;
	HAL_Delay(1);
	if (err != MMC_NO_ERROR) return err;

	/* field = (after_SET - after_RESET) / 2, the offset term cancels */
	cx = ((float)((int32_t)a.x - (int32_t)b.x)) * 0.5f;
	cy = ((float)((int32_t)a.y - (int32_t)b.y)) * 0.5f;
	cz = ((float)((int32_t)a.z - (int32_t)b.z)) * 0.5f;

	/* Convert counts to gauss and compute the vector length. */
	f->x = cx / MMC_COUNTS_PER_GAUSS;
	f->y = cy / MMC_COUNTS_PER_GAUSS;
	f->z = cz / MMC_COUNTS_PER_GAUSS;
	f->norm = sqrtf(f->x * f->x + f->y * f->y + f->z * f->z);
	return MMC_NO_ERROR;
}

/* Measure the chip temperature in degrees Celsius. */
MMC5983_Error_TypeDef MMC5983_Temp_Read(MMC5983_HW_InitTypeDef *h, float *deg_c)
{
	uint8_t raw = 0;
	MMC5983_Error_TypeDef err;

	if (!bus_valid(h) || !deg_c) return MMC_PARAM_ERROR;
	/* Trigger a temperature conversion and wait for its done flag. */
	err = trigger_and_wait(h, MMC_C0_TM_T, MMC_STATUS_MEAS_T_DONE);
	if (err != MMC_NO_ERROR) return err;

	err = MMC5983_SingleRegister_Read(h, MMC_DATAT, &raw);
	if (err != MMC_NO_ERROR) return err;

	*deg_c = -75.0f + 0.8f * (float)raw;   /* -75 C at code 0, 0.8 C/LSB */
	return MMC_NO_ERROR;
}

/* The 18-bit value is unsigned. Convert to a wide signed type BEFORE subtracting
 * the zero point, otherwise readings below zero underflow into huge positives. */
void MMC5983_Raw_To_Field(const MMC5983_Data_TypeDef *d, MMC5983_Field_TypeDef *f)
{
	if (!d || !f) return;
	/* (counts - 131072) / 16384 = field in gauss */
	f->x = (float)((int32_t)d->x - MMC_COUNTS_ZERO) / MMC_COUNTS_PER_GAUSS;
	f->y = (float)((int32_t)d->y - MMC_COUNTS_ZERO) / MMC_COUNTS_PER_GAUSS;
	f->z = (float)((int32_t)d->z - MMC_COUNTS_ZERO) / MMC_COUNTS_PER_GAUSS;
	/* Total field strength regardless of direction. */
	f->norm = sqrtf(f->x * f->x + f->y * f->y + f->z * f->z);
}

/* Warns when any axis is within 3% of its limit: the field is too strong and
 * the reading may be clipped. */
bool MMC5983_Is_Saturated(const MMC5983_Data_TypeDef *d)
{
	const int32_t limit = (int32_t)((float)MMC_COUNTS_ZERO * 0.97f);
	int32_t c[3];
	int i;

	if (!d) return false;
	/* Signed counts relative to the zero point. */
	c[0] = (int32_t)d->x - MMC_COUNTS_ZERO;
	c[1] = (int32_t)d->y - MMC_COUNTS_ZERO;
	c[2] = (int32_t)d->z - MMC_COUNTS_ZERO;
	for (i = 0; i < 3; i++) {
		if (c[i] > limit || c[i] < -limit) return true;
	}
	return false;
}

/* =====================================================================
 * Self-test
 * ===================================================================== */

/* Applies the on-chip test field in + and - direction and checks that the output
 * moves in opposite directions by at least MMC_SELFTEST_MIN_COUNTS. Keep the
 * sensor away from changing external fields while this runs. */
MMC5983_Error_TypeDef MMC5983_Self_Test(MMC5983_HW_InitTypeDef *h)
{
	MMC5983_Data_TypeDef base, p, m;   /* baseline, +test field, -test field */
	MMC5983_Error_TypeDef err, restore;
	int32_t dp[3], dm[3];              /* change per axis for +/- test field */
	int i, big = 0;                    /* big = axis with the largest response */

	if (!bus_valid(h)) return MMC_PARAM_ERROR;
	if (continuous(h)) return MMC_STATE_ERROR;
	const uint8_t saved = h->INT_CTRL_3_Reg;   /* to restore when finished */
	/* Same as saved, but with both test coils off. */
	const uint8_t neutral = (uint8_t)(saved & ~(MMC_C3_ST_ENP | MMC_C3_ST_ENM));

	/* Sequence: baseline, positive coil, negative coil. Each step runs only
	 * if the previous one succeeded. */
	err = MMC5983_SingleRegister_Write(h, MMC_INTERNAL_CONTROL_3, neutral);
	if (err == MMC_NO_ERROR) err = MMC5983_Measure(h, &base);
	if (err == MMC_NO_ERROR)
		err = MMC5983_SingleRegister_Write(h, MMC_INTERNAL_CONTROL_3, neutral | MMC_C3_ST_ENP);
	if (err == MMC_NO_ERROR) err = MMC5983_Measure(h, &p);
	if (err == MMC_NO_ERROR)
		err = MMC5983_SingleRegister_Write(h, MMC_INTERNAL_CONTROL_3, neutral | MMC_C3_ST_ENM);
	if (err == MMC_NO_ERROR) err = MMC5983_Measure(h, &m);

	/* Always switch the test coils back to their previous state. */
	restore = MMC5983_SingleRegister_Write(h, MMC_INTERNAL_CONTROL_3, saved);
	if (restore != MMC_NO_ERROR) return restore;
	if (err != MMC_NO_ERROR) return err;

	/* How far each axis moved compared with the baseline. */
	dp[0] = (int32_t)p.x - (int32_t)base.x;  dm[0] = (int32_t)m.x - (int32_t)base.x;
	dp[1] = (int32_t)p.y - (int32_t)base.y;  dm[1] = (int32_t)m.y - (int32_t)base.y;
	dp[2] = (int32_t)p.z - (int32_t)base.z;  dm[2] = (int32_t)m.z - (int32_t)base.z;

	/* Axis with the largest response to the + field */
	for (i = 1; i < 3; i++) {
		int32_t a = dp[i] < 0 ? -dp[i] : dp[i];
		int32_t b = dp[big] < 0 ? -dp[big] : dp[big];
		if (a > b) big = i;
	}

	{
		int32_t ap = dp[big] < 0 ? -dp[big] : dp[big];   /* |response to +| */
		int32_t am = dm[big] < 0 ? -dm[big] : dm[big];   /* |response to -| */

		/* Both responses must be large enough to be a real signal. */
		if (ap < MMC_SELFTEST_MIN_COUNTS || am < MMC_SELFTEST_MIN_COUNTS) {
			return MMC_SELFTEST_ERROR;
		}
		if ((dp[big] > 0) == (dm[big] > 0)) {   /* must move in opposite directions */
			return MMC_SELFTEST_ERROR;
		}
	}
	return MMC_NO_ERROR;   /* sensor responded correctly to a known field */
}
