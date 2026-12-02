/**
 * @file    rm3100.h
 * @brief   PNI RM3100 Geomagnetic Sensor Driver for STM32U5 HAL — I2C only,
 *          non-blocking.
 *
 * NON-BLOCKING MODEL
 *   Every function returns straight away; none waits for the bus or the
 *   sensor. An operation (init, configure, measure) is started by one call
 *   and then runs in the background:
 *     - I2C transfers use HAL_I2C_Mem_Read_IT / HAL_I2C_Mem_Write_IT, and
 *       their completion interrupts move the operation on;
 *     - waits (10 ms power-up, data-ready) are timed by RM3100_Process(),
 *       which you call regularly, e.g. on every pass of the main loop.
 *   When RM3100_IsBusy() turns false, RM3100_GetResult() says how it went,
 *   and a new measurement is collected with RM3100_GetData().
 *
 * REQUIRED HOOK-UP
 *   1. I2C event and error interrupts enabled for the bus (CubeMX: I2Cx ->
 *      NVIC Settings -> both ticked).
 *   2. The HAL callbacks forwarded to the driver (see rm3100_hal_callbacks.c):
 *        HAL_I2C_MemTxCpltCallback -> RM3100_I2C_TxCpltCallback
 *        HAL_I2C_MemRxCpltCallback -> RM3100_I2C_RxCpltCallback
 *        HAL_I2C_ErrorCallback     -> RM3100_I2C_ErrorCallback
 *   3. RM3100_Process(&dev) called regularly (every 1 ms or more often is
 *      ideal; it only checks timers and returns).
 *   Call the start functions and RM3100_Process() from the same context
 *   (normally the main loop).
 */

#ifndef RM3100_H
#define RM3100_H

#include "stm32u5xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/* -----------------------------------------------------------------------
 * Register addresses
 * ----------------------------------------------------------------------- */
#define RM3100_REG_POLL     0x00
#define RM3100_REG_CMM      0x01
#define RM3100_REG_CCX      0x04
#define RM3100_REG_TMRC     0x0B
#define RM3100_REG_MX       0x24
#define RM3100_REG_BIST     0x33
#define RM3100_REG_STATUS   0x34
#define RM3100_REG_HSHAKE   0x35
#define RM3100_REG_REVID    0x36

/* -----------------------------------------------------------------------
 * CMM register bits
 * Bit 7 LDM | 6 CMZ | 5 CMY | 4 CMX | 3 DRDM1 | 2 DRDM0 | 1 ALARM | 0 START
 * (RM3100 User Manual, section 5.2 and Table 5-3). DRDM = 00 raises DRDY
 * only together with an alarm, so it must not be left at 00 when the alarm
 * feature is unused.
 * ----------------------------------------------------------------------- */
#define RM3100_CMM_START        (1 << 0)
#define RM3100_CMM_ALARM        (1 << 1)
#define RM3100_CMM_DRDM_ANY     (1 << 2)  /* DRDM=01: DRDY after any single axis    */
#define RM3100_CMM_DRDM_ALL     (2 << 2)  /* DRDM=10: DRDY after all requested axes */
#define RM3100_CMM_CMX          (1 << 4)
#define RM3100_CMM_CMY          (1 << 5)
#define RM3100_CMM_CMZ          (1 << 6)
#define RM3100_CMM_ALL_AXES     (RM3100_CMM_CMX | RM3100_CMM_CMY | \
                                 RM3100_CMM_CMZ | RM3100_CMM_DRDM_ALL | \
                                 RM3100_CMM_START)   /* = 0x79 */

/* -----------------------------------------------------------------------
 * POLL register bits
 * ----------------------------------------------------------------------- */
#define RM3100_POLL_PMX     (1 << 4)
#define RM3100_POLL_PMY     (1 << 5)
#define RM3100_POLL_PMZ     (1 << 6)
#define RM3100_POLL_ALL     (RM3100_POLL_PMX | RM3100_POLL_PMY | \
                             RM3100_POLL_PMZ)        /* = 0x70 */

/* -----------------------------------------------------------------------
 * STATUS register
 * ----------------------------------------------------------------------- */
#define RM3100_STATUS_DRDY  (1 << 7)

/* -----------------------------------------------------------------------
 * TMRC update rates
 * Default 0x96 -> ~37 Hz
 * ----------------------------------------------------------------------- */
#define RM3100_TMRC_600HZ   0x92
#define RM3100_TMRC_300HZ   0x93
#define RM3100_TMRC_150HZ   0x94
#define RM3100_TMRC_75HZ    0x95
#define RM3100_TMRC_37HZ    0x96
#define RM3100_TMRC_18HZ    0x97
#define RM3100_TMRC_9HZ     0x98
#define RM3100_TMRC_4_5HZ   0x99
#define RM3100_TMRC_2_3HZ   0x9A

/* -----------------------------------------------------------------------
 * Cycle count presets (practical range: 30-400)
 * ----------------------------------------------------------------------- */
#define RM3100_CC_50        50
#define RM3100_CC_100       100
#define RM3100_CC_200       200    /* default */

/* -----------------------------------------------------------------------
 * I2C slave address (8-bit HAL format)
 *
 * Base address bits [6:2] = 0b01000 (hardware-fixed by PNI).
 * SA1 = MagI2C pin 28,  SA0 = MagI2C pin 3.
 *
 *   SA1  SA0   8-bit addr
 *    0    0      0x20  <- most common, both address pins to GND
 *    0    1      0x22
 *    1    0      0x24
 *    1    1      0x26
 *
 * Also: pin 22 (I2CEN) must be pulled HIGH to enable I2C mode.
 * ----------------------------------------------------------------------- */
#define RM3100_I2C_ADDR_00  0x20
#define RM3100_I2C_ADDR_01  0x22
#define RM3100_I2C_ADDR_10  0x24
#define RM3100_I2C_ADDR_11  0x26

/* -----------------------------------------------------------------------
 * Timing
 * ----------------------------------------------------------------------- */
#define RM3100_HAL_TIMEOUT        10   /* ms: longest one I2C transfer may take
                                          before it is given up (TIMEOUT)     */
#define RM3100_POWERUP_DELAY_MS   10   /* ms: settle time before Init reads  */
#define RM3100_OP_TIMEOUT_MS      50   /* ms: limit for init / config ops    */
#define RM3100_SINGLE_TIMEOUT_MS  50   /* ms: limit for a single measurement
                                          (conversion ~7 ms at CC=200)       */
#define RM3100_STATUS_POLL_MS     1    /* ms: STATUS poll interval when the
                                          DRDY pin is not wired              */

/* Most RM3100 handles the driver can track at once (4 I2C addresses).    */
#define RM3100_MAX_DEVICES        4

/* -----------------------------------------------------------------------
 * Return codes
 * ----------------------------------------------------------------------- */
typedef enum {
    RM3100_OK      =  0,
    RM3100_ERROR   = -1,
    RM3100_TIMEOUT = -2,
    RM3100_BUSY    = -3,   /* an operation is still running */
} RM3100_Status;

/* -----------------------------------------------------------------------
 * Measurement result
 * Each axis is a 24-bit 2's complement value sign-extended into int32_t.
 * ----------------------------------------------------------------------- */
typedef struct {
    int32_t x;
    int32_t y;
    int32_t z;
} RM3100_Data;

/* One step of a background operation (internal). */
typedef struct {
    uint8_t  type;     /* write, read, timed wait, wait for data-ready */
    uint8_t  reg;      /* register for write / read                    */
    uint8_t  len;      /* bytes to write / read                        */
    uint8_t  txOff;    /* offset of the write data in txBuf            */
    uint16_t ms;       /* duration of a timed wait                     */
} RM3100_Step;

/* -----------------------------------------------------------------------
 * Driver handle
 * Fill in the first four fields before calling any API function. The
 * rest belongs to the driver: declare the handle static or initialise it
 * with = {0} so it starts cleared.
 * The driver remembers the handle (so the I2C callbacks can find it) from
 * its first operation until RM3100_DeInit(): it must stay valid that long,
 * so use a static or global handle, not a local variable.
 * ----------------------------------------------------------------------- */
typedef struct {
    I2C_HandleTypeDef  *hi2c;
    uint8_t             i2cAddr;    /* use one of RM3100_I2C_ADDR_xx above */

    /* DRDY pin — optional but recommended.
     * Set drdyPort = NULL to fall back to polling the STATUS register.    */
    GPIO_TypeDef       *drdyPort;
    uint16_t            drdyPin;

    /* ---- Driver state: do not modify ---- */
    volatile bool          busy;       /* operation running                 */
    volatile RM3100_Status result;     /* outcome of the last operation     */
    volatile uint8_t       phase;      /* idle, waiting, transfer in flight */
    uint8_t                op;         /* which operation                   */
    uint8_t                step;       /* current step                      */
    uint8_t                nSteps;
    RM3100_Step            steps[3];
    uint8_t                txBuf[6];   /* write data (must outlive the IT transfer) */
    uint8_t                rxBuf[9];   /* read data                         */
    uint32_t               opStart;    /* HAL tick at operation start       */
    uint32_t               opTimeout;  /* ms                                */
    uint32_t               waitStart;  /* HAL tick at start of current wait */
    uint32_t               xferStart;  /* HAL tick at start of transfer     */
    uint8_t                revid;      /* last REVID read                   */
    RM3100_Data            data;       /* last measurement                  */
    volatile bool          newData;    /* data not yet collected            */
} RM3100_HandleTypeDef;

/* -----------------------------------------------------------------------
 * Start an operation — all return immediately.
 *   RM3100_OK    operation started; watch RM3100_IsBusy()/RM3100_GetResult()
 *   RM3100_BUSY  another operation is still running; nothing was started
 *   RM3100_ERROR bad handle, or the I2C peripheral refused the transfer
 * ----------------------------------------------------------------------- */

/** Wait RM3100_POWERUP_DELAY_MS, then read REVID and check it (0x00 or 0xFF
 *  means no sensor). Start this once after MX_I2Cx_Init(). */
RM3100_Status RM3100_Init(RM3100_HandleTypeDef *dev);

/** Write the same cycle count to all three axes (default is 200). */
RM3100_Status RM3100_SetCycleCount(RM3100_HandleTypeDef *dev,
                                    uint16_t cycleCount);

/** Start continuous measurement mode at the given TMRC rate. */
RM3100_Status RM3100_StartCMM(RM3100_HandleTypeDef *dev, uint8_t tmrc);

/** Stop continuous measurement mode. */
RM3100_Status RM3100_StopCMM(RM3100_HandleTypeDef *dev);

/** Trigger one measurement on all axes, wait for data-ready (DRDY pin or
 *  STATUS polling, up to RM3100_SINGLE_TIMEOUT_MS) and read X/Y/Z.
 *  Collect the result with RM3100_GetData(). */
RM3100_Status RM3100_StartSingleMeasurement(RM3100_HandleTypeDef *dev);

/** For continuous mode: wait for data-ready (up to timeoutMs) and read
 *  X/Y/Z. With the DRDY pin high already, the read starts at once.
 *  Collect the result with RM3100_GetData(). */
RM3100_Status RM3100_StartRead(RM3100_HandleTypeDef *dev, uint32_t timeoutMs);

/** Read REVID; collect it with RM3100_GetRevID(). */
RM3100_Status RM3100_ReadRevID(RM3100_HandleTypeDef *dev);

/** Make the driver forget the handle (e.g. before it goes out of scope).
 *  RM3100_BUSY if an operation is still running (nothing changed). */
RM3100_Status RM3100_DeInit(RM3100_HandleTypeDef *dev);

/* -----------------------------------------------------------------------
 * Keep operations moving
 * ----------------------------------------------------------------------- */

/** Call regularly (main loop). Times the waits, polls data-ready, retries a
 *  transfer the bus was too busy to start, and enforces the timeouts.
 *  Never waits itself. */
void RM3100_Process(RM3100_HandleTypeDef *dev);

/** Forward the HAL I2C callbacks here. Each returns true if the transfer
 *  belonged to an RM3100 handle, false otherwise (pass it on to other
 *  drivers on the same bus). */
bool RM3100_I2C_TxCpltCallback(I2C_HandleTypeDef *hi2c);
bool RM3100_I2C_RxCpltCallback(I2C_HandleTypeDef *hi2c);
bool RM3100_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c);

/* -----------------------------------------------------------------------
 * Results — all return immediately
 * ----------------------------------------------------------------------- */

/** true while an operation is running. */
bool RM3100_IsBusy(const RM3100_HandleTypeDef *dev);

/** Outcome of the last operation: RM3100_OK, RM3100_ERROR, RM3100_TIMEOUT,
 *  or RM3100_BUSY while it is still running.
 *  After RM3100_TIMEOUT from a transfer that never finished, the I2C bus is
 *  stuck: re-initialise the I2C peripheral (HAL_I2C_DeInit + HAL_I2C_Init)
 *  before the next operation. */
RM3100_Status RM3100_GetResult(const RM3100_HandleTypeDef *dev);

/** true when a measurement is waiting to be collected with GetData(). */
bool RM3100_DataReady(const RM3100_HandleTypeDef *dev);

/** Copy the latest measurement into *out. Returns true if it is new since
 *  the last call, false if there is nothing new (*out is then unchanged). */
bool RM3100_GetData(RM3100_HandleTypeDef *dev, RM3100_Data *out);

/** REVID from the last Init or ReadRevID. */
uint8_t RM3100_GetRevID(const RM3100_HandleTypeDef *dev);

/**
 * Convert a raw axis count to microtesla.
 * Pass the same cycleCount you used when taking the measurement.
 */
float RM3100_ToMicroTesla(int32_t raw, uint16_t cycleCount);

#endif /* RM3100_H */
