/*
 * CubeMX example for MMC5983MA on four-wire STM32F4 SPI.
 *
 * MEMSIC MMC5983-B, Rev A, connector table:
 *   P1-1 CS  -> MAG_CS              P2-1 SDO -> SPI1_MISO
 *   P1-2 NC  -> leave open          P2-2 SDA -> SPI1_MOSI (sensor SDI)
 *   P1-3 VDD -> 3.3 V               P2-3 SCL -> SPI1_SCK
 *   P1-4 GND -> STM32 ground        P2-4 INT -> optional MAG_INT EXTI input
 * Rev A shows VDDIO at the second pad in the board outline. P1-2 is NC
 * in the connector table and schematic. Match the revision of your board.
 *
 * Configure SPI1 as an 8-bit, MSB-first, full-duplex master with software NSS.
 * Use mode 3 (CPOL High, CPHA 2 Edge), up to 10 MHz. Configure MAG_CS as a
 * push-pull GPIO output, initially high. Route printf to your console. With
 * newlib-nano, enable float printf (-u _printf_float). Link libm for sqrtf.
 *
 * In the USER CODE section of main(), after MX_GPIO_Init() and MX_SPI1_Init(),
 * call mag_demo_polled() or mag_demo_continuous(). Each runs its own loop.
 * For interrupts, label the rising-edge EXTI input MAG_INT, enable its IRQ,
 * and call mag_demo_interrupt(). If your application defines its own
 * HAL_GPIO_EXTI_Callback(), compile this example with MMC5983_EXTERNAL_EXTI_CALLBACK
 * defined and call mag_on_exti(GPIO_Pin) inside your existing callback.
 *
 * WHAT THIS FILE IS
 * -----------------
 * A demonstration, not part of the library. It shows three ways to use it:
 *   1. mag_demo_polled()    - one-shot offset-free style readings in a loop
 *   2. mag_demo_continuous()- the sensor measures by itself, we poll its flag
 *   3. mag_demo_interrupt() - same, but the INT pin tells us when data is ready
 */
#include "main.h"        /* CubeMX-generated: pin names (MAG_CS_*), HAL includes */
#include "MMC5983.h"     /* the driver */
#include <stdio.h>       /* printf */

/* The SPI handle CubeMX generates in main.c. */
extern SPI_HandleTypeDef hspi1;
/* The one sensor object used by all the demos below. */
static MMC5983_HW_InitTypeDef mag;

/* Only exists if you configured a MAG_INT pin in CubeMX. The interrupt
 * handler sets it; the main loop reads and clears it. volatile because it is
 * changed from interrupt context. */
#if defined(MAG_INT_Pin)
static volatile bool data_ready_irq;
#endif

/* Helper: if a driver call failed, print which operation and the error code,
 * and return false. Returns true on success. Keeps the demo code short. */
static bool ok(const char *operation, MMC5983_Error_TypeDef err)
{
	if (err == MMC_NO_ERROR) return true;
	printf("MMC5983 %s failed (error %u)\r\n", operation, (unsigned)err);
	return false;
}

/* Helper: initialise the sensor with the given bandwidth and report success. */
static bool init_sensor(uint8_t bandwidth)
{
	if (!ok("init", MMC5983_Init(&mag, &hspi1, MAG_CS_GPIO_Port, MAG_CS_Pin, bandwidth))) return false;
	printf("MMC5983MA detected (product ID 0x%02X)\r\n", (unsigned)MMC_DEVICE_ID);
	return true;
}

/* DEMO 1: simple polled readings. Each loop triggers one measurement, reads
 * it, converts it to gauss and prints it, plus the temperature. */
void mag_demo_polled(void)
{
	MMC5983_Data_TypeDef raw;      /* raw 18-bit counts */
	MMC5983_Field_TypeDef field;   /* converted gauss values */
	float temp;

	if (!init_sensor(MMC_BW_0100)) return;   /* 8 ms measurement time */
	for (;;) {
		if (!ok("measure", MMC5983_Measure(&mag, &raw))) return;
		MMC5983_Raw_To_Field(&raw, &field);
		printf("X=%.4f Y=%.4f Z=%.4f G  |B|=%.4f G", field.x, field.y, field.z, field.norm);
		if (MMC5983_Temp_Read(&mag, &temp) == MMC_NO_ERROR)
			printf("  T=%.1f C\r\n", temp);
		else
			printf("  temperature unavailable\r\n");
		HAL_Delay(100);   /* about 10 prints per second */
	}
}

/* Call this when the INT pin interrupt fires. It only records that it
 * happened. SPI traffic stays in the main loop, never in interrupt context. */
/* The IRQ callback only records an edge. Foreground code owns the SPI bus. */
void mag_on_exti(uint16_t gpio_pin)
{
#if defined(MAG_INT_Pin)
	if (gpio_pin == MAG_INT_Pin) data_ready_irq = true;
#else
	(void)gpio_pin;   /* no INT pin configured; nothing to do */
#endif
}

/* HAL calls this function for every EXTI (pin-change) interrupt. It is
 * defined here only if you have not defined your own; otherwise call
 * mag_on_exti() from yours. */
#if defined(MAG_INT_Pin) && !defined(MMC5983_EXTERNAL_EXTI_CALLBACK)
void HAL_GPIO_EXTI_Callback(uint16_t gpio_pin)
{
	mag_on_exti(gpio_pin);
}
#endif

/* Turn on the sensor's "measurement done" signal on its INT pin. */
void mag_enable_interrupt(void)
{
	(void)ok("enable interrupt", MMC5983_Set_Interrupt_Measurement(&mag));
}

/* Both modes print the latest sample. Console speed can limit throughput. */
/* Shared engine for demos 2 and 3. use_interrupt == false: poll the status
 * register every millisecond. use_interrupt == true: only look at the sensor
 * after the INT pin interrupt flagged new data. */
static void stream(bool use_interrupt)
{
	uint32_t last_sample;   /* time of the last good sample, for the watchdog */
	bool have_event;        /* is it time to look at the sensor? */
	uint8_t status;
	MMC5983_Data_TypeDef raw;
	MMC5983_Field_TypeDef field;

	if (use_interrupt) {
#if defined(MAG_INT_Pin)
		data_ready_irq = false;   /* ignore any stale event */
#else
		printf("Configure MAG_INT in CubeMX to use the interrupt example.\r\n");
		return;
#endif
	}
	/* Setup: 4 ms bandwidth (fast enough for 100 Hz), 100 Hz output rate,
	 * a periodic SET every 100 samples, optional INT pin, then start. */
	if (!init_sensor(MMC_BW_0200)) return;
	if (!ok("output rate", MMC5983_Set_Output_DataRate(&mag, MMC_ODR_0100))) return;
	if (!ok("periodic SET", MMC5983_Set_Operation_Rate(&mag, MMC_SET_0100))) return;
	if (use_interrupt && !ok("enable interrupt", MMC5983_Set_Interrupt_Measurement(&mag))) return;
	if (!ok("start continuous", MMC5983_Set_Continuous_Measurement(&mag))) return;

	last_sample = HAL_GetTick();
	for (;;) {
		have_event = true;   /* polling mode: always check */
#if defined(MAG_INT_Pin)
		if (use_interrupt) {
			/* Interrupt mode: only check if the ISR flagged new data. */
			have_event = data_ready_irq;
			if (have_event) data_ready_irq = false;
		}
#endif
		if (have_event) {
			if (!ok("read status", MMC5983_Status_Read(&mag, &status))) break;
			if (status & MMC_STATUS_MEAS_M_DONE) {   /* a new sample is ready */
				if (!ok("read sample", MMC5983_Data_Read(&mag, &raw))) break;
				/* Clear the done flag (write 1 to clear). This also
				 * releases the INT pin. */
				if (!ok("acknowledge sample", MMC5983_SingleRegister_Write(
				        &mag, MMC_STATUS, MMC_STATUS_MEAS_M_DONE))) break;
				MMC5983_Raw_To_Field(&raw, &field);
				printf("X=%.4f Y=%.4f Z=%.4f G%s\r\n", field.x, field.y, field.z,
				       MMC5983_Is_Saturated(&raw) ? " (near full scale)" : "");
				last_sample = HAL_GetTick();   /* feed the watchdog */
			}
		}
		/* Watchdog: if nothing arrived for 500 ms something is wrong
		 * (wiring, SPI, or the INT pin), so report it and stop. */
		if ((HAL_GetTick() - last_sample) >= 500u) {
			printf("No sample for 500 ms. Check SPI%s.\r\n", use_interrupt ? " and MAG_INT/EXTI" : "");
			break;
		}
		HAL_Delay(1);   /* don't hammer the bus */
	}
	/* Leave the sensor in a clean state when the loop exits. */
	(void)ok("stop continuous", MMC5983_Stop_Continuous_Measurement(&mag));
}

/* DEMO 2: continuous mode, polling the status flag. */
void mag_demo_continuous(void)
{
	stream(false);
}

/* DEMO 3: continuous mode, driven by the INT pin. */
void mag_demo_interrupt(void)
{
	stream(true);
}
