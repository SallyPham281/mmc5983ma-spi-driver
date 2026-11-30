/*
 * MMC5983.h - MMC5983MA magnetometer driver, SPI, STM32 HAL
 *
 * Based on the driver by Nathan Netzel (MIT). Extended with 18-bit data,
 * status handling, SET/RESET offset cancellation, temperature, continuous
 * mode and self-test.
 *
 * SPDX-License-Identifier: MIT
 */

#ifndef INC_MMC5983_H_
#define INC_MMC5983_H_

#include "stm32f4xx_hal.h"   /* change to your family's HAL header if needed */
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------- Registers ---------------- */
#define MMC_DATA_ADDRESS_INIT        0x00
#define MMC_DATAX0                   0x00
#define MMC_DATAX1                   0x01
#define MMC_DATAY0                   0x02
#define MMC_DATAY1                   0x03
#define MMC_DATAZ0                   0x04
#define MMC_DATAZ1                   0x05
#define MMC_DATAXYZ2                 0x06
#define MMC_DATAT                    0x07
#define MMC_STATUS                   0x08
#define MMC_INTERNAL_CONTROL_0       0x09
#define MMC_INTERNAL_CONTROL_1       0x0A
#define MMC_INTERNAL_CONTROL_2       0x0B
#define MMC_INTERNAL_CONTROL_3       0x0C
#define MMC_ID_REG                   0x2F

#define MMC_DEVICE_ID                0x30

/* ---------------- Status register (0x08) ---------------- */
#define MMC_STATUS_MEAS_M_DONE       0x01
#define MMC_STATUS_MEAS_T_DONE       0x02
#define MMC_STATUS_OTP_RD_DONE       0x10

/* ---------------- Control 0 (0x09, write-only) ---------------- */
#define MMC_C0_TM_M                  0x01   /* self-clearing */
#define MMC_C0_TM_T                  0x02   /* self-clearing */
#define MMC_INT_DATA_READY           0x04   /* INT_meas_done_en */
#define MMC_C0_SET                   0x08   /* self-clearing */
#define MMC_C0_RESET                 0x10   /* self-clearing */
#define MMC_AUTO_SET_RESET_ENABLE    0x20   /* Auto_SR_en */
#define MMC_C0_OTP_READ              0x40

/* Bits of CTRL0 that persist (kept in the shadow register) */
#define MMC_C0_PERSISTENT_MASK       (MMC_INT_DATA_READY | MMC_AUTO_SET_RESET_ENABLE)

/* ---------------- Control 1 (0x0A, write-only) ---------------- */
#define MMC_C1_BW_MASK               0x03
#define MMC5983_SW_Reset_Mask        0x80

/* Bandwidth / measurement time */
#define MMC_BW_0100                  0x00   /* 8 ms   */
#define MMC_BW_0200                  0x01   /* 4 ms   */
#define MMC_BW_0400                  0x02   /* 2 ms   */
#define MMC_BW_0800                  0x03   /* 0.5 ms */

/* ---------------- Control 2 (0x0B, write-only) ---------------- */
#define MMC_C2_ODR_MASK              0x07
#define MMC_MEASUREMODE              0x08   /* Cmm_en: continuous mode */
#define MMC_C2_PRD_MASK              0x70
#define MMC_SET_ENABLE               0x80   /* En_prd_set */

/* Continuous mode output data rate (CM_FREQ). 200 Hz needs BW >= 0200,
 * 1000 Hz needs BW = 0800. */
#define MMC_ODR_OFF                  0x00
#define MMC_ODR_0001                 0x01
#define MMC_ODR_0010                 0x02
#define MMC_ODR_0020                 0x03
#define MMC_ODR_0050                 0x04
#define MMC_ODR_0100                 0x05
#define MMC_ODR_0200                 0x06
#define MMC_ODR_1000                 0x07

/* Periodic SET: one SET every N measurements */
#define MMC_SET_0001                 0x00
#define MMC_SET_0025                 0x10
#define MMC_SET_0075                 0x20
#define MMC_SET_0100                 0x30
#define MMC_SET_0250                 0x40
#define MMC_SET_0500                 0x50
#define MMC_SET_1000                 0x60
#define MMC_SET_2000                 0x70

/* ---------------- Control 3 (0x0C, write-only) ---------------- */
#define MMC_C3_ST_ENP                0x02
#define MMC_C3_ST_ENM                0x04

/* ---------------- SPI commands ---------------- */
/* Bit 7 = 1 for read, 0 for write. Address is the low 6 bits. Burst reads
 * auto-increment with the same command byte. */
#define MMC_Read_Command             0x80
#define MMC_Write_command            0x00

/* ---------------- Misc ---------------- */
#define MMC_Timeout                  10      /* SPI timeout, ms */
#define MMC_MEAS_TIMEOUT_MS          25u     /* measurement-done timeout */
#define MMC_COUNTS_ZERO              131072  /* 2^17: zero-field output */
#define MMC_COUNTS_PER_GAUSS         16384.0f
#define MMC_GAUSS_TO_UT              100.0f
#define MMC_SELFTEST_MIN_COUNTS      200     /* diagnostic threshold in raw counts */

/* ---------------- Types ---------------- */
typedef enum {
	MMC_NO_ERROR           = 0x00U,
	MMC_ERROR              = 0x01U,
	MMC_HAL_ERROR          = 0x02U,
	MMC_INV_REG_DATA_READ  = 0x03U,
	MMC_ID_VERIFY_ERROR    = 0x04U,
	MMC_TIMEOUT            = 0x05U,
	MMC_PARAM_ERROR        = 0x06U,
	MMC_SELFTEST_ERROR     = 0x07U,
	MMC_STATE_ERROR        = 0x08U, /* mode incompatible with requested operation */
	MMC_SPI_CONFIG_ERROR   = 0x09U  /* see CubeMX SPI settings in the example */
} MMC5983_Error_TypeDef;

typedef struct {
	SPI_HandleTypeDef *SPIhandler;
	GPIO_TypeDef      *CS_GPIOport;
	uint16_t           CS_GPIOpin;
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
MMC5983_Error_TypeDef MMC5983_ID_Verify(MMC5983_HW_InitTypeDef *h);
MMC5983_Error_TypeDef MMC5983_SW_Reset(MMC5983_HW_InitTypeDef *h);
MMC5983_Error_TypeDef MMC5983_Set_Bandwidth(MMC5983_HW_InitTypeDef *h, uint8_t bw);
MMC5983_Error_TypeDef MMC5983_Enable_Auto_Set_Reset(MMC5983_HW_InitTypeDef *h);
MMC5983_Error_TypeDef MMC5983_Disable_Auto_Set_Reset(MMC5983_HW_InitTypeDef *h);

/* ---------------- Continuous mode / interrupt ---------------- */
MMC5983_Error_TypeDef MMC5983_Set_Output_DataRate(MMC5983_HW_InitTypeDef *h, uint8_t odr);
MMC5983_Error_TypeDef MMC5983_Set_Operation_Rate(MMC5983_HW_InitTypeDef *h, uint8_t set_rate);
MMC5983_Error_TypeDef MMC5983_Set_Continuous_Measurement(MMC5983_HW_InitTypeDef *h);
MMC5983_Error_TypeDef MMC5983_Stop_Continuous_Measurement(MMC5983_HW_InitTypeDef *h);
/* Routes "measurement done" to the INT pin. Clear it with MMC5983_Clear_Status(). */
MMC5983_Error_TypeDef MMC5983_Set_Interrupt_Measurement(MMC5983_HW_InitTypeDef *h);

/* ---------------- Measurements ---------------- */
MMC5983_Error_TypeDef MMC5983_Status_Read(MMC5983_HW_InitTypeDef *h, uint8_t *status);
MMC5983_Error_TypeDef MMC5983_Clear_Status(MMC5983_HW_InitTypeDef *h);
/* Reads the 7 data bytes and builds 18-bit values (does not trigger anything). */
MMC5983_Error_TypeDef MMC5983_Data_Read(MMC5983_HW_InitTypeDef *h, MMC5983_Data_TypeDef *d);
/* Stop continuous acquisition before one-shot, temperature, manual pulse/pair,
 * or self-test operations. Call these blocking APIs from one foreground context. */
MMC5983_Error_TypeDef MMC5983_Measure(MMC5983_HW_InitTypeDef *h, MMC5983_Data_TypeDef *d);
/* Manual SET/RESET pair; returns offset-cancelled field. Auto SET/RESET is suspended
 * for the duration of the call. */
MMC5983_Error_TypeDef MMC5983_Measure_SetReset(MMC5983_HW_InitTypeDef *h, MMC5983_Field_TypeDef *f);
MMC5983_Error_TypeDef MMC5983_Set_Reset_Pulse(MMC5983_HW_InitTypeDef *h, bool set);
MMC5983_Error_TypeDef MMC5983_Temp_Read(MMC5983_HW_InitTypeDef *h, float *deg_c);
void MMC5983_Raw_To_Field(const MMC5983_Data_TypeDef *d, MMC5983_Field_TypeDef *f);
/* True if any axis is within 3% of full scale */
bool MMC5983_Is_Saturated(const MMC5983_Data_TypeDef *d);

/* ---------------- Diagnostics ---------------- */
MMC5983_Error_TypeDef MMC5983_Self_Test(MMC5983_HW_InitTypeDef *h);

/* ---------------- Low level ---------------- */
MMC5983_Error_TypeDef MMC5983_SingleRegister_Read(MMC5983_HW_InitTypeDef *h, uint8_t reg, uint8_t *pData);
MMC5983_Error_TypeDef MMC5983_SingleRegister_Write(MMC5983_HW_InitTypeDef *h, uint8_t reg, uint8_t data);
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
