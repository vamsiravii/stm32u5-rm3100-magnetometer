/**
 * @file    rm3100_example.c
 * @brief   RM3100 I2C usage examples for STM32U5 (non-blocking driver)
 *
 * Paste the relevant snippet into main.c after MX_I2Cx_Init() is called.
 * None of the driver calls below wait: each starts an operation, and the
 * main loop keeps it moving with RM3100_Process() and collects the result.
 *
 * CubeMX I2C settings:
 *   Mode:            I2C
 *   Speed:           Standard (100 kHz) or Fast (400 kHz)
 *   Address bits:    7-bit
 *   NVIC Settings:   I2Cx event interrupt AND error interrupt enabled
 *   No DMA required.
 * The HAL I2C callbacks must reach the driver: see rm3100_hal_callbacks.c.
 *
 * Wiring:
 *   STM32 SDA   ->  RM3100 pin 1  (SDA)        — with 4.7k pull-up to VDD
 *   STM32 SCL   ->  RM3100 pin 27 (SCL)        — with 4.7k pull-up to VDD
 *   STM32 GPIO  ->  RM3100 pin 23 (DRDY)       — optional input
 *   RM3100 pin 22 (I2CEN) pulled HIGH           — REQUIRED for I2C mode
 *   RM3100 pin  3 (SA1)   to GND or VDD        — address bit 1
 *   RM3100 pin 28 (SA0)   to GND or VDD        — address bit 0
 *   RM3100 pins 2, 20 (RES) pulled to GND
 */

#include "main.h"     /* Error_Handler() */
#include "rm3100.h"
#include <stdio.h>    /* printf via SWO or UART redirect */

extern I2C_HandleTypeDef hi2c1;   /* match your CubeMX handle name */

/* Adjust to match your GPIO assignment for the DRDY pin.
 * If DRDY is not wired, set drdyPort = NULL in the handle below.        */
#define DRDY_PORT   GPIOB
#define DRDY_PIN    GPIO_PIN_0

/* =========================================================================
 * Shared handle — initialise once, reuse everywhere. Static, so the
 * driver's own fields start cleared.
 * ========================================================================= */
static RM3100_HandleTypeDef rm = {
    .hi2c      = &hi2c1,
    .i2cAddr   = RM3100_I2C_ADDR_00,   /* SA1=GND, SA0=GND -> 0x20      */
    .drdyPort  = DRDY_PORT,            /* set NULL to poll STATUS reg     */
    .drdyPin   = DRDY_PIN,
};

/* Start an operation and drive it to the end. Only for one-time setup
 * before the main loop (the same pattern RM3100_Test_RunAll uses).      */
static RM3100_Status run_to_end(RM3100_Status started)
{
    if (started != RM3100_OK)
        return started;
    while (RM3100_IsBusy(&rm))
        RM3100_Process(&rm);
    return RM3100_GetResult(&rm);
}

static void print_uT(const RM3100_Data *d)
{
    float x = RM3100_ToMicroTesla(d->x, RM3100_CC_200);
    float y = RM3100_ToMicroTesla(d->y, RM3100_CC_200);
    float z = RM3100_ToMicroTesla(d->z, RM3100_CC_200);
    printf("X=%6.2f  Y=%6.2f  Z=%6.2f uT\r\n", x, y, z);
}

/* =========================================================================
 * Example 1 — Single measurements from the main loop
 *
 * One measurement is started whenever the previous one has finished; the
 * loop keeps running in between (a conversion takes ~7 ms at CC=200).
 * ========================================================================= */
void example_single_shot(void)
{
    /* Setup: init + cycle count (each finishes within milliseconds) */
    if (run_to_end(RM3100_Init(&rm)) != RM3100_OK) {
        /* Likely causes: wrong address, I2CEN pin not HIGH, bad wiring   */
        Error_Handler();
    }
    (void)run_to_end(RM3100_SetCycleCount(&rm, RM3100_CC_200));

    RM3100_Data data;
    (void)RM3100_StartSingleMeasurement(&rm);

    while (1) {
        RM3100_Process(&rm);              /* returns at once */

        if (!RM3100_IsBusy(&rm)) {
            if (RM3100_GetResult(&rm) == RM3100_OK && RM3100_GetData(&rm, &data))
                print_uT(&data);
            (void)RM3100_StartSingleMeasurement(&rm);   /* next one */
        }

        /* ... other work runs here on every pass ... */
    }
}

/* =========================================================================
 * Example 2 — Continuous measurement mode
 *
 * The sensor measures by itself at the chosen rate. StartRead waits (in
 * the background) for data-ready, then reads X/Y/Z.
 * ========================================================================= */
void example_continuous(void)
{
    if (run_to_end(RM3100_Init(&rm)) != RM3100_OK)
        Error_Handler();
    (void)run_to_end(RM3100_SetCycleCount(&rm, RM3100_CC_200));

    /* Start at ~37 Hz. Replace with any RM3100_TMRC_xxx constant.        */
    if (run_to_end(RM3100_StartCMM(&rm, RM3100_TMRC_37HZ)) != RM3100_OK)
        Error_Handler();

    RM3100_Data data;
    (void)RM3100_StartRead(&rm, 100);     /* wait up to 100 ms per sample  */

    while (1) {
        RM3100_Process(&rm);

        if (!RM3100_IsBusy(&rm)) {
            if (RM3100_GetData(&rm, &data))
                print_uT(&data);
            (void)RM3100_StartRead(&rm, 100);
        }

        /* ... other work runs here on every pass ... */
    }
    /* To stop: start RM3100_StopCMM(&rm) and let it finish. */
}

/* =========================================================================
 * Example 3 — Continuous mode, read started by the DRDY interrupt
 *
 * Wire DRDY to an STM32 EXTI pin configured for rising-edge trigger.
 * In CubeMX: GPIO -> EXTI with "Rising edge" and NVIC enabled.
 * The read starts as soon as the sensor has data; the main loop never
 * polls the sensor.
 * ========================================================================= */

volatile bool drdy_flag = false;

/* In stm32u5xx_it.c, inside EXTIx_IRQHandler -> HAL_GPIO_EXTI_IRQHandler,
 * the HAL will call this callback automatically:                           */
void HAL_GPIO_EXTI_Rising_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == DRDY_PIN)
        drdy_flag = true;
}

void example_interrupt_driven(void)
{
    if (run_to_end(RM3100_Init(&rm)) != RM3100_OK)
        Error_Handler();
    (void)run_to_end(RM3100_SetCycleCount(&rm, RM3100_CC_200));
    (void)run_to_end(RM3100_StartCMM(&rm, RM3100_TMRC_37HZ));

    RM3100_Data data;

    while (1) {
        RM3100_Process(&rm);

        if (drdy_flag && !RM3100_IsBusy(&rm)) {
            drdy_flag = false;
            (void)RM3100_StartRead(&rm, 100);   /* DRDY is high: reads at once */
        }

        if (RM3100_GetData(&rm, &data))
            print_uT(&data);

        /* MCU is free to do other work here between readings */
    }
}
