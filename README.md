# RM3100 Magnetometer Driver for STM32U5

A small I2C driver for the PNI **RM3100** geomagnetic sensor, written against the STM32 HAL for an **STM32U575ZI**, plus a set of test routines you can watch live in STM32CubeIDE.

## What it does

- Reads all three axes (X, Y, Z) over I2C
- Single-shot and continuous measurement modes, with nine selectable update rates from about 2.3 Hz to 600 Hz
- Adjustable cycle count (resolution vs. speed trade-off)
- Optional DRDY pin for interrupt-style readiness, with automatic fallback to polling the status register
- **Non-blocking**: every call returns at once; I2C transfers are interrupt-driven and waits are timed in the background, so the main loop never stalls on the sensor
- Converts raw 24-bit counts to microtesla

## Files

| File | Purpose |
|---|---|
| `Core/Inc/rm3100.h`, `Core/Src/rm3100.c` | The driver: register map, handle struct and public API (non-blocking) |
| `Core/Src/rm3100_hal_callbacks.c` | Forwards the HAL I2C completion and error callbacks to the driver |
| `Core/Src/rm3100_example.c` | Copy-paste usage snippets and wiring notes |
| `Core/Inc/rm3100_test.h`, `Core/Src/rm3100_test.c` | Three bring-up tests (single-shot, continuous stream of 50 samples, raw vs. microtesla), results exposed as globals for CubeIDE *Live Expressions*; run step by step from the main loop or all at once |
| `mag.ioc` | CubeMX configuration (I2C1 on PB6/PB9 with event and error interrupts enabled, UART4 on PA0/PA1) |
| `tests/` | Host tests of the driver against a simulated RM3100 (`sh tests/run.sh`, no board needed) |

The rest of `Core/` and `Drivers/` is CubeMX-generated HAL code.

## Quick start

1. Open the project in **STM32CubeIDE** and let it build.
2. Wire the sensor to I2C1 (SCL on PB6, SDA on PB9, both with pull-ups). The RM3100's `I2CEN` pin must be pulled high to select I2C mode. Full pin notes are at the top of [`rm3100_example.c`](Core/Src/rm3100_example.c).
3. Run the test suite from `main()` after `MX_I2C1_Init()`. Either step it from the main loop, which keeps the loop free for other work:

   ```c
   RM3100_Test_Start(&hi2c1, RM3100_I2C_ADDR_00);
   while (1) {
       RM3100_Test_Process();   // returns at once
       /* other work */
   }
   ```

   or run it to the end in one call (about 1.7 s): `RM3100_Test_RunAll(&hi2c1, RM3100_I2C_ADDR_00);`

   Note that `main.c` does not call the driver yet. As committed it only initializes the peripherals.
4. Start a debug session, add the variables listed at the top of `rm3100_test.c` to *Live Expressions*, and watch `test_status`.

## Using the driver

No driver function waits. A start function begins an operation and returns at once; `RM3100_Process()` (called on every main-loop pass) and the I2C interrupts carry it through; `RM3100_IsBusy()`, `RM3100_GetResult()` and `RM3100_GetData()` collect the outcome.

```c
static RM3100_HandleTypeDef mag = {          // static: driver fields start cleared
    .hi2c     = &hi2c1,
    .i2cAddr  = RM3100_I2C_ADDR_00,          // both address pins to GND
    .drdyPort = NULL,                        // NULL = poll the status register
};

RM3100_Init(&mag);                           // 10 ms power-up wait + REVID check, in the background

while (1) {
    RM3100_Process(&mag);                    // returns at once

    if (!RM3100_IsBusy(&mag)) {
        RM3100_Data raw;
        if (RM3100_GetData(&mag, &raw)) {
            float x_uT = RM3100_ToMicroTesla(raw.x, 200);
        }
        RM3100_StartSingleMeasurement(&mag); // or RM3100_StartRead() in continuous mode
    }
    /* other work */
}
```

| Function | Starts |
|---|---|
| `RM3100_Init()` | 10 ms power-up wait, then REVID read and check |
| `RM3100_SetCycleCount()` | Cycle count write for all three axes |
| `RM3100_StartCMM()`, `RM3100_StopCMM()` | Continuous measurement mode on / off |
| `RM3100_StartSingleMeasurement()` | One measurement: POLL write, wait for data-ready (up to 50 ms), X/Y/Z read |
| `RM3100_StartRead()` | Continuous mode: wait for data-ready (your timeout), X/Y/Z read |
| `RM3100_ReadRevID()` | REVID read (`RM3100_GetRevID()`) |

Requirements: I2C1 event and error interrupts enabled (done in `mag.ioc`), and the HAL I2C callbacks forwarded to the driver (done in `rm3100_hal_callbacks.c`; if another driver also needs those HAL callbacks, delete that file and forward from your own). `RM3100_GetResult()` returns `RM3100_TIMEOUT` if the sensor never signals data-ready or a transfer never finishes; after a stuck transfer, re-initialise I2C1 before the next operation.

## Status

Work in progress. The driver (now non-blocking), an example and bring-up tests are in place, and the driver passes host tests against a simulated sensor. The project's `main.c` does not use them yet, and the non-blocking version has not been run on hardware yet.

## Hardware

- MCU: STM32U575ZITxQ
- Sensor: PNI RM3100 (I2C, address `0x20` with both address pins grounded)
- Toolchain: STM32CubeIDE
