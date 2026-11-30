/*
 * MMC5983.h - MMC5983MA magnetometer driver, SPI, STM32 HAL
 *
 * Based on the driver by Nathan Netzel (MIT). Extended with 18-bit data,
 * status handling, SET/RESET offset cancellation, temperature, continuous
 * mode and self-test.
 *
 * SPDX-License-Identifier: MIT
 *
 * WHAT THIS FILE IS
 * -----------------
 * The public interface of the driver. It contains:
 *   1. Register addresses of the sensor
 *   2. Bit masks for the individual settings inside those registers
 *   3. Error codes, the handle struct and the data structs
 *   4. Prototypes of every function you can call
 * Include this file in your own code; the implementation is in MMC5983.c.
 */

/* Include guard: prevents this header from being processed twice. */
#ifndef INC_MMC5983_H_
#define INC_MMC5983_H_

#include "stm32f4xx_hal.h"   /* change to your family's HAL header if needed */
#include <stdint.h>          /* fixed-width types: uint8_t, int32_t, ... */
#include <stdbool.h>         /* bool, true, false */

/* Lets C++ projects call these C functions without name mangling. */
#ifdef __cplusplus
extern "C" {
#endif

/* ---------------- Registers ----------------
 * Every value inside the sensor lives at a numbered address (register).
 * To read or write something you send its address over SPI. */
#define MMC_DATA_ADDRESS_INIT        0x00   /* first data register; burst reads start here */
#define MMC_DATAX0                   0x00   /* X axis, high byte */
#define MMC_DATAX1                   0x01   /* X axis, middle byte */
#define MMC_DATAY0                   0x02   /* Y axis, high byte */
#define MMC_DATAY1                   0x03   /* Y axis, middle byte */
#define MMC_DATAZ0                   0x04   /* Z axis, high byte */
#define MMC_DATAZ1                   0x05   /* Z axis, middle byte */
#define MMC_DATAXYZ2                 0x06   /* lowest 2 bits of each axis, packed together */
#define MMC_DATAT                    0x07   /* temperature, 8 bits */
#define MMC_STATUS                   0x08   /* status flags (measurement done, etc.) */
#define MMC_INTERNAL_CONTROL_0       0x09   /* triggers, SET/RESET, interrupt enable */
#define MMC_INTERNAL_CONTROL_1       0x0A   /* bandwidth, software reset */
#define MMC_INTERNAL_CONTROL_2       0x0B   /* continuous mode settings */
#define MMC_INTERNAL_CONTROL_3       0x0C   /* self-test coils */
#define MMC_ID_REG                   0x2F   /* product ID register */

/* Value the ID register must contain; used to confirm the chip is present. */
#define MMC_DEVICE_ID                0x30

/* ---------------- Status register (0x08) ----------------
 * Read this to find out whether a measurement has finished. */
#define MMC_STATUS_MEAS_M_DONE       0x01   /* magnetic measurement finished */
#define MMC_STATUS_MEAS_T_DONE       0x02   /* temperature measurement finished */
#define MMC_STATUS_OTP_RD_DONE       0x10   /* factory calibration data loaded */

/* ---------------- Control 0 (0x09, write-only) ----------------
 * "Write-only" means you cannot read it back, so the driver keeps its own
 * copy (shadow register) of what it wrote. */
#define MMC_C0_TM_M                  0x01   /* start a magnetic measurement; self-clearing */
#define MMC_C0_TM_T                  0x02   /* start a temperature measurement; self-clearing */
#define MMC_INT_DATA_READY           0x04   /* INT_meas_done_en: INT pin fires when done */
#define MMC_C0_SET                   0x08   /* fire a SET pulse through the coil; self-clearing */
#define MMC_C0_RESET                 0x10   /* fire a RESET pulse; self-clearing */
#define MMC_AUTO_SET_RESET_ENABLE    0x20   /* Auto_SR_en: chip does SET/RESET automatically */
#define MMC_C0_OTP_READ              0x40   /* re-read factory calibration data */

/* Bits of CTRL0 that stay set (the others clear themselves, so they must
 * never be stored in the shadow register). */
#define MMC_C0_PERSISTENT_MASK       (MMC_INT_DATA_READY | MMC_AUTO_SET_RESET_ENABLE)

/* ---------------- Control 1 (0x0A, write-only) ---------------- */
#define MMC_C1_BW_MASK               0x03   /* the two bandwidth bits */
#define MMC5983_SW_Reset_Mask        0x80   /* writing this bit resets the whole chip */

/* Bandwidth / measurement time: shorter time = faster but noisier. */
#define MMC_BW_0100                  0x00   /* 8 ms   */
#define MMC_BW_0200                  0x01   /* 4 ms   */
#define MMC_BW_0400                  0x02   /* 2 ms   */
#define MMC_BW_0800                  0x03   /* 0.5 ms */

/* ---------------- Control 2 (0x0B, write-only) ---------------- */
#define MMC_C2_ODR_MASK              0x07   /* bits holding the output data rate */
#define MMC_MEASUREMODE              0x08   /* Cmm_en: continuous mode on/off */
#define MMC_C2_PRD_MASK              0x70   /* bits holding the periodic-SET interval */
#define MMC_SET_ENABLE               0x80   /* En_prd_set: enable periodic SET */

/* Continuous mode output data rate (CM_FREQ). 200 Hz needs BW >= 0200,
 * 1000 Hz needs BW = 0800. */
#define MMC_ODR_OFF                  0x00   /* continuous mode off */
#define MMC_ODR_0001                 0x01   /* 1 Hz */
#define MMC_ODR_0010                 0x02   /* 10 Hz */
#define MMC_ODR_0020                 0x03   /* 20 Hz */
#define MMC_ODR_0050                 0x04   /* 50 Hz */
#define MMC_ODR_0100                 0x05   /* 100 Hz */
#define MMC_ODR_0200                 0x06   /* 200 Hz */
#define MMC_ODR_1000                 0x07   /* 1000 Hz */

/* Periodic SET: one SET every N measurements */
#define MMC_SET_0001                 0x00   /* every measurement */
#define MMC_SET_0025                 0x10   /* every 25 */
#define MMC_SET_0075                 0x20   /* every 75 */
#define MMC_SET_0100                 0x30   /* every 100 */
#define MMC_SET_0250                 0x40   /* every 250 */
#define MMC_SET_0500                 0x50   /* every 500 */
#define MMC_SET_1000                 0x60   /* every 1000 */
#define MMC_SET_2000                 0x70   /* every 2000 */

/* ---------------- Control 3 (0x0C, write-only) ---------------- */
#define MMC_C3_ST_ENP                0x02   /* self-test coil, positive direction */
#define MMC_C3_ST_ENM                0x04   /* self-test coil, negative direction */

/* ---------------- SPI commands ---------------- */
/* Bit 7 = 1 for read, 0 for write. Address is the low 6 bits. Burst reads
 * auto-increment with the same command byte. */
#define MMC_Read_Command             0x80   /* OR'ed into the address byte for a read */
#define MMC_Write_command            0x00   /* write needs no flag */

/* ---------------- Misc ---------------- */
#define MMC_Timeout                  10      /* SPI timeout, ms */
#define MMC_MEAS_TIMEOUT_MS          25u     /* measurement-done timeout */
#define MMC_COUNTS_ZERO              131072  /* 2^17: zero-field output */
#define MMC_COUNTS_PER_GAUSS         16384.0f /* sensitivity of the 18-bit output */
#define MMC_GAUSS_TO_UT              100.0f   /* 1 gauss = 100 microtesla */
#define MMC_SELFTEST_MIN_COUNTS      200     /* diagnostic threshold in raw counts */

/* ---------------- Types ---------------- */
/* Every function returns one of these so the caller can see what went wrong. */
typedef enum {
	MMC_NO_ERROR           = 0x00U,  /* success */
	MMC_ERROR              = 0x01U,  /* generic failure */
	MMC_HAL_ERROR          = 0x02U,  /* the STM32 SPI transfer failed */
	MMC_INV_REG_DATA_READ  = 0x03U,  /* register contained unexpected data */
	MMC_ID_VERIFY_ERROR    = 0x04U,  /* ID register did not read 0x30 */
	MMC_TIMEOUT            = 0x05U,  /* measurement never finished */
	MMC_PARAM_ERROR        = 0x06U,  /* bad argument (NULL pointer, out of range) */
	MMC_SELFTEST_ERROR     = 0x07U,  /* self-test response too small / wrong direction */
	MMC_STATE_ERROR        = 0x08U, /* mode incompatible with requested operation */
	MMC_SPI_CONFIG_ERROR   = 0x09U  /* see CubeMX SPI settings in the example */
} MMC5983_Error_TypeDef;

/* The "handle": one of these represents one sensor. Pass a pointer to it
 * into every driver function. */
typedef struct {
	SPI_HandleTypeDef *SPIhandler;   /* which STM32 SPI peripheral to use */
	GPIO_TypeDef      *CS_GPIOport;  /* port of the chip-select pin */
	uint16_t           CS_GPIOpin;   /* pin mask of the chip-select pin */
	uint8_t            SPI_Timeout;     /* ms */
	/* Shadow copies: the control registers are write-only */
	uint8_t            INT_CTRL_0_Reg;  /* only persistent bits are kept */
	uint8_t            INT_CTRL_1_Reg;
	uint8_t            INT_CTRL_2_Reg;
	uint8_t            INT_CTRL_3_Reg;
} MMC5983_HW_InitTypeDef;

/* Raw 18-bit unsigned output, 131072 = zero field */
typedef struct {
	uint32_t x, y, z;
} MMC5983_Data_TypeDef;

/* Converted field in gauss (1 G = 100 uT) */
typedef struct {
	float x, y, z;
	float norm;     /* magnitude, sqrt(x^2 + y^2 + z^2) */
} MMC5983_Field_TypeDef;

/* ---------------- Setup ---------------- */
/* Fills the handler, verifies the ID, resets, sets bandwidth, enables Auto SET/RESET. */
MMC5983_Error_TypeDef MMC5983_Init(MMC5983_HW_InitTypeDef *h, SPI_HandleTypeDef *hspi,
                                   GPIO_TypeDef *cs_port, uint16_t cs_pin, uint8_t bw);
/* Reads the ID register and checks it is 0x30. */
MMC5983_Error_TypeDef MMC5983_ID_Verify(MMC5983_HW_InitTypeDef *h);
/* Resets the chip to power-on defaults. */
MMC5983_Error_TypeDef MMC5983_SW_Reset(MMC5983_HW_InitTypeDef *h);
/* Selects one of the MMC_BW_* bandwidth settings. */
MMC5983_Error_TypeDef MMC5983_Set_Bandwidth(MMC5983_HW_InitTypeDef *h, uint8_t bw);
/* Turns the chip's automatic SET/RESET offset cancellation on or off. */
MMC5983_Error_TypeDef MMC5983_Enable_Auto_Set_Reset(MMC5983_HW_InitTypeDef *h);
MMC5983_Error_TypeDef MMC5983_Disable_Auto_Set_Reset(MMC5983_HW_InitTypeDef *h);

/* ---------------- Continuous mode / interrupt ---------------- */
/* Choose the data rate first (MMC_ODR_*), then enable continuous mode. */
MMC5983_Error_TypeDef MMC5983_Set_Output_DataRate(MMC5983_HW_InitTypeDef *h, uint8_t odr);
/* Choose how often a periodic SET pulse happens (MMC_SET_*). */
MMC5983_Error_TypeDef MMC5983_Set_Operation_Rate(MMC5983_HW_InitTypeDef *h, uint8_t set_rate);
MMC5983_Error_TypeDef MMC5983_Set_Continuous_Measurement(MMC5983_HW_InitTypeDef *h);
MMC5983_Error_TypeDef MMC5983_Stop_Continuous_Measurement(MMC5983_HW_InitTypeDef *h);
/* Routes "measurement done" to the INT pin. Clear it with MMC5983_Clear_Status(). */
MMC5983_Error_TypeDef MMC5983_Set_Interrupt_Measurement(MMC5983_HW_InitTypeDef *h);

/* ---------------- Measurements ---------------- */
/* Reads the status register into *status. */
MMC5983_Error_TypeDef MMC5983_Status_Read(MMC5983_HW_InitTypeDef *h, uint8_t *status);
/* Clears the "measurement done" flags (write-1-to-clear). */
MMC5983_Error_TypeDef MMC5983_Clear_Status(MMC5983_HW_InitTypeDef *h);
/* Reads the 7 data bytes and builds 18-bit values (does not trigger anything). */
MMC5983_Error_TypeDef MMC5983_Data_Read(MMC5983_HW_InitTypeDef *h, MMC5983_Data_TypeDef *d);
/* Stop continuous acquisition before one-shot, temperature, manual pulse/pair,
 * or self-test operations. Call these blocking APIs from one foreground context. */
MMC5983_Error_TypeDef MMC5983_Measure(MMC5983_HW_InitTypeDef *h, MMC5983_Data_TypeDef *d);
/* Manual SET/RESET pair; returns offset-cancelled field. Auto SET/RESET is suspended
 * for the duration of the call. */
MMC5983_Error_TypeDef MMC5983_Measure_SetReset(MMC5983_HW_InitTypeDef *h, MMC5983_Field_TypeDef *f);
/* Fires a single SET (set=true) or RESET (set=false) pulse. */
MMC5983_Error_TypeDef MMC5983_Set_Reset_Pulse(MMC5983_HW_InitTypeDef *h, bool set);
/* Measures temperature in degrees Celsius. */
MMC5983_Error_TypeDef MMC5983_Temp_Read(MMC5983_HW_InitTypeDef *h, float *deg_c);
/* Converts raw counts to gauss and computes the magnitude. */
void MMC5983_Raw_To_Field(const MMC5983_Data_TypeDef *d, MMC5983_Field_TypeDef *f);
/* True if any axis is within 3% of full scale */
bool MMC5983_Is_Saturated(const MMC5983_Data_TypeDef *d);

/* ---------------- Diagnostics ---------------- */
/* Uses the on-chip test coils to verify the sensor responds to a known field. */
MMC5983_Error_TypeDef MMC5983_Self_Test(MMC5983_HW_InitTypeDef *h);

/* ---------------- Low level ---------------- */
/* Direct register access, for anything the higher-level functions don't cover. */
MMC5983_Error_TypeDef MMC5983_SingleRegister_Read(MMC5983_HW_InitTypeDef *h, uint8_t reg, uint8_t *pData);
MMC5983_Error_TypeDef MMC5983_SingleRegister_Write(MMC5983_HW_InitTypeDef *h, uint8_t reg, uint8_t data);
/* Drive the chip-select pin low (selected) or high (deselected). */
void enableCS_MMC5983(GPIO_TypeDef *port, uint16_t pin);
void disableCS_MMC5983(GPIO_TypeDef *port, uint16_t pin);

/* Optional CubeMX example entry points (implemented in MMC5983_example.c). */
void mag_demo_polled(void);
void mag_demo_continuous(void);
/* Interrupt example requires the MAG_INT pin label in main.h. */
void mag_demo_interrupt(void);
void mag_enable_interrupt(void);
void mag_on_exti(uint16_t gpio_pin);

#ifdef __cplusplus
}
#endif

#endif /* INC_MMC5983_H_ */
