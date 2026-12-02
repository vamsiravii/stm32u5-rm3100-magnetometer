/**
 * @file    rm3100.c
 * @brief   PNI RM3100 driver — non-blocking I2C implementation for STM32U5 HAL
 *
 * How it works
 *   Each public start function copies a short list of steps into the handle
 *   (write a register, read registers, wait some ms, wait for data-ready)
 *   and starts the first one. I2C steps run as interrupt-driven HAL
 *   transfers; their completion callbacks start the next step. Waits are
 *   checked by RM3100_Process(). Nothing in this file ever loops waiting
 *   for the bus, the sensor or the clock.
 *
 * Who touches the handle when (no locking needed beyond this):
 *   phase IDLE / WAIT    -> only the caller's context (start functions,
 *                           RM3100_Process); no transfer is in flight.
 *   phase XFER / STATUS  -> only the I2C interrupt callbacks, except the
 *                           RM3100_Process watchdog, which runs with
 *                           interrupts briefly disabled.
 */

#include "rm3100.h"

/* =========================================================================
 * Internal definitions
 * ========================================================================= */

/* Handle phase */
#define PHASE_IDLE      0U   /* no operation running                         */
#define PHASE_WAIT      1U   /* timed wait, data-ready wait, or retry pending */
#define PHASE_XFER      2U   /* a step's I2C transfer is in flight            */
#define PHASE_STATUS    3U   /* a STATUS poll (inside a data-ready wait) is in flight */

/* Step types */
#define STEP_WRITE      1U
#define STEP_READ       2U
#define STEP_WAIT_MS    3U
#define STEP_WAIT_DRDY  4U

/* Operations (only INIT needs special handling of its result) */
#define OP_NONE         0U
#define OP_INIT         1U
#define OP_OTHER        2U

/* Brief critical section for the few places both contexts meet. */
#define RM3100_ENTER_CRITICAL(saved)  do { (saved) = __get_PRIMASK(); __disable_irq(); } while (0)
#define RM3100_EXIT_CRITICAL(saved)   __set_PRIMASK(saved)

/* Handles with an operation started, so the callbacks (which only get the
 * I2C handle) can find which RM3100 a transfer belongs to.              */
static RM3100_HandleTypeDef *s_devices[RM3100_MAX_DEVICES];

static void begin_step(RM3100_HandleTypeDef *dev);

/* =========================================================================
 * Internal helpers
 * ========================================================================= */

/**
 * Convert three raw bytes (MSB first) to a sign-extended int32_t.
 * The RM3100 result is 24-bit 2's complement; bit 23 is the sign bit.
 */
static int32_t sign_extend24(uint8_t b2, uint8_t b1, uint8_t b0)
{
    uint32_t u = ((uint32_t)b2 << 16) | ((uint32_t)b1 << 8) | b0;
    if (u & 0x00800000UL)
        u |= 0xFF000000UL;
    return (int32_t)u;
}

/** Remember a handle so callbacks can find it. false if the table is full. */
static bool register_device(RM3100_HandleTypeDef *dev)
{
    int freeSlot = -1;
    for (int i = 0; i < RM3100_MAX_DEVICES; i++) {
        if (s_devices[i] == dev)
            return true;
        if (s_devices[i] == NULL && freeSlot < 0)
            freeSlot = i;
    }
    if (freeSlot < 0)
        return false;
    s_devices[freeSlot] = dev;
    return true;
}

/** Handle whose transfer is in flight on this I2C bus, or NULL. */
static RM3100_HandleTypeDef *find_active(I2C_HandleTypeDef *hi2c, bool statusOk)
{
    for (int i = 0; i < RM3100_MAX_DEVICES; i++) {
        RM3100_HandleTypeDef *dev = s_devices[i];
        if (dev != NULL && dev->hi2c == hi2c &&
            (dev->phase == PHASE_XFER || (statusOk && dev->phase == PHASE_STATUS)))
            return dev;
    }
    return NULL;
}

/** End the running operation with the given outcome. */
static void finish(RM3100_HandleTypeDef *dev, RM3100_Status status)
{
    dev->phase  = PHASE_IDLE;
    dev->result = status;
    dev->busy   = false;
}

/**
 * Start one interrupt-driven transfer and return at once.
 * phase is set before the HAL call because the completion interrupt may
 * run before the HAL call returns. If the bus is busy (HAL_BUSY), the
 * handle goes back to WAIT and RM3100_Process() retries.
 */
static void start_transfer(RM3100_HandleTypeDef *dev, uint8_t reg,
                           uint8_t *buf, uint16_t len, bool isRead,
                           uint8_t phase)
{
    HAL_StatusTypeDef hs;

    dev->phase     = phase;
    dev->xferStart = HAL_GetTick();

    if (isRead)
        hs = HAL_I2C_Mem_Read_IT(dev->hi2c, dev->i2cAddr, reg,
                                 I2C_MEMADD_SIZE_8BIT, buf, len);
    else
        hs = HAL_I2C_Mem_Write_IT(dev->hi2c, dev->i2cAddr, reg,
                                  I2C_MEMADD_SIZE_8BIT, buf, len);

    if (hs == HAL_BUSY)
        dev->phase = PHASE_WAIT;          /* bus in use: retry later */
    else if (hs != HAL_OK)
        finish(dev, RM3100_ERROR);
}

/** Start the transfer of the current WRITE or READ step. */
static void start_step_transfer(RM3100_HandleTypeDef *dev)
{
    const RM3100_Step *s = &dev->steps[dev->step];

    if (s->type == STEP_WRITE)
        start_transfer(dev, s->reg, &dev->txBuf[s->txOff], s->len, false, PHASE_XFER);
    else
        start_transfer(dev, s->reg, dev->rxBuf, s->len, true, PHASE_XFER);
}

/** Read the STATUS register once (inside a data-ready wait). */
static void poll_status(RM3100_HandleTypeDef *dev)
{
    dev->waitStart = HAL_GetTick();
    start_transfer(dev, RM3100_REG_STATUS, dev->rxBuf, 1, true, PHASE_STATUS);
}

/** true if the DRDY pin is wired and high. */
static bool drdy_pin_high(const RM3100_HandleTypeDef *dev)
{
    return (dev->drdyPort != NULL) &&
           (HAL_GPIO_ReadPin(dev->drdyPort, dev->drdyPin) == GPIO_PIN_SET);
}

/** Move to the next step. */
static void advance(RM3100_HandleTypeDef *dev)
{
    dev->step++;
    begin_step(dev);
}

/** Start the current step; finish the operation after the last one. */
static void begin_step(RM3100_HandleTypeDef *dev)
{
    while (dev->step < dev->nSteps) {
        const RM3100_Step *s = &dev->steps[dev->step];

        switch (s->type) {
        case STEP_WRITE:
        case STEP_READ:
            start_step_transfer(dev);
            return;

        case STEP_WAIT_MS:
            dev->waitStart = HAL_GetTick();
            dev->phase     = PHASE_WAIT;
            return;

        case STEP_WAIT_DRDY:
            if (dev->drdyPort != NULL) {
                if (drdy_pin_high(dev)) {
                    dev->step++;          /* data already ready: go straight on */
                    continue;
                }
                dev->waitStart = HAL_GetTick();
                dev->phase     = PHASE_WAIT;
            } else {
                poll_status(dev);         /* no pin: ask the sensor */
            }
            return;

        default:
            finish(dev, RM3100_ERROR);
            return;
        }
    }

    finish(dev, RM3100_OK);
}

/** Use the bytes of a finished READ step. */
static RM3100_Status handle_read(RM3100_HandleTypeDef *dev)
{
    const RM3100_Step *s = &dev->steps[dev->step];

    if (s->reg == RM3100_REG_REVID) {
        dev->revid = dev->rxBuf[0];
        /* 0x00 or 0xFF almost always means no device on the bus */
        if (dev->op == OP_INIT && (dev->revid == 0x00 || dev->revid == 0xFF))
            return RM3100_ERROR;
    } else if (s->reg == RM3100_REG_MX) {
        /* [MX2][MX1][MX0][MY2][MY1][MY0][MZ2][MZ1][MZ0];
         * reading these registers clears DRDY in the sensor */
        dev->data.x  = sign_extend24(dev->rxBuf[0], dev->rxBuf[1], dev->rxBuf[2]);
        dev->data.y  = sign_extend24(dev->rxBuf[3], dev->rxBuf[4], dev->rxBuf[5]);
        dev->data.z  = sign_extend24(dev->rxBuf[6], dev->rxBuf[7], dev->rxBuf[8]);
        dev->newData = true;
    }
    return RM3100_OK;
}

/**
 * Common start: refuse if busy, load the steps and write data, start the
 * first step. Returns RM3100_OK if the operation is under way (or already
 * finished OK), otherwise its error.
 */
static RM3100_Status begin_op(RM3100_HandleTypeDef *dev, uint8_t op,
                              const RM3100_Step *steps, uint8_t nSteps,
                              const uint8_t *tx, uint8_t txLen,
                              uint32_t timeoutMs)
{
    if (dev == NULL || dev->hi2c == NULL || nSteps > 3 || txLen > sizeof(dev->txBuf))
        return RM3100_ERROR;
    if (dev->busy)
        return RM3100_BUSY;
    if (!register_device(dev))
        return RM3100_ERROR;

    for (uint8_t i = 0; i < nSteps; i++)
        dev->steps[i] = steps[i];
    for (uint8_t i = 0; i < txLen; i++)
        dev->txBuf[i] = tx[i];

    dev->op        = op;
    dev->nSteps    = nSteps;
    dev->step      = 0;
    dev->opStart   = HAL_GetTick();
    dev->opTimeout = timeoutMs;
    dev->result    = RM3100_BUSY;
    dev->busy      = true;

    begin_step(dev);

    return dev->busy ? RM3100_OK : dev->result;
}

/* =========================================================================
 * Public API — start operations
 * ========================================================================= */

RM3100_Status RM3100_Init(RM3100_HandleTypeDef *dev)
{
    static const RM3100_Step steps[] = {
        { STEP_WAIT_MS, 0, 0, 0, RM3100_POWERUP_DELAY_MS },
        { STEP_READ, RM3100_REG_REVID, 1, 0, 0 },
    };

    if (dev != NULL && !dev->busy) {
        dev->newData = false;
        dev->revid   = 0;
    }
    return begin_op(dev, OP_INIT, steps, 2, NULL, 0, RM3100_OP_TIMEOUT_MS);
}

RM3100_Status RM3100_ReadRevID(RM3100_HandleTypeDef *dev)
{
    static const RM3100_Step steps[] = {
        { STEP_READ, RM3100_REG_REVID, 1, 0, 0 },
    };
    return begin_op(dev, OP_OTHER, steps, 1, NULL, 0, RM3100_OP_TIMEOUT_MS);
}

RM3100_Status RM3100_SetCycleCount(RM3100_HandleTypeDef *dev,
                                    uint16_t cycleCount)
{
    /*
     * Write 6 bytes starting at CCX (0x04).
     * Layout: [X_MSB][X_LSB][Y_MSB][Y_LSB][Z_MSB][Z_LSB]
     * Registers auto-increment so one transaction covers all three axes.
     */
    static const RM3100_Step steps[] = {
        { STEP_WRITE, RM3100_REG_CCX, 6, 0, 0 },
    };
    uint8_t msb = (uint8_t)(cycleCount >> 8);
    uint8_t lsb = (uint8_t)(cycleCount & 0xFF);
    uint8_t buf[6] = { msb, lsb, msb, lsb, msb, lsb };

    return begin_op(dev, OP_OTHER, steps, 1, buf, 6, RM3100_OP_TIMEOUT_MS);
}

RM3100_Status RM3100_StartCMM(RM3100_HandleTypeDef *dev, uint8_t tmrc)
{
    /* Set update rate first (writing TMRC while CMM is running stops CMM),
     * then enable CMM on all 3 axes; DRDY goes HIGH after all three. */
    static const RM3100_Step steps[] = {
        { STEP_WRITE, RM3100_REG_TMRC, 1, 0, 0 },
        { STEP_WRITE, RM3100_REG_CMM,  1, 1, 0 },
    };
    uint8_t buf[2] = { tmrc, RM3100_CMM_ALL_AXES };   /* 0x79 */

    return begin_op(dev, OP_OTHER, steps, 2, buf, 2, RM3100_OP_TIMEOUT_MS);
}

RM3100_Status RM3100_StopCMM(RM3100_HandleTypeDef *dev)
{
    static const RM3100_Step steps[] = {
        { STEP_WRITE, RM3100_REG_CMM, 1, 0, 0 },
    };
    uint8_t buf[1] = { 0x00 };

    return begin_op(dev, OP_OTHER, steps, 1, buf, 1, RM3100_OP_TIMEOUT_MS);
}

RM3100_Status RM3100_StartSingleMeasurement(RM3100_HandleTypeDef *dev)
{
    /* Write 0x70 to POLL (measure X, Y and Z), wait for data-ready
     * (~7 ms at CC=200), then read the 9 result bytes. */
    static const RM3100_Step steps[] = {
        { STEP_WRITE, RM3100_REG_POLL, 1, 0, 0 },
        { STEP_WAIT_DRDY, 0, 0, 0, 0 },
        { STEP_READ, RM3100_REG_MX, 9, 0, 0 },
    };
    uint8_t buf[1] = { RM3100_POLL_ALL };

    return begin_op(dev, OP_OTHER, steps, 3, buf, 1, RM3100_SINGLE_TIMEOUT_MS);
}

RM3100_Status RM3100_StartRead(RM3100_HandleTypeDef *dev, uint32_t timeoutMs)
{
    static const RM3100_Step steps[] = {
        { STEP_WAIT_DRDY, 0, 0, 0, 0 },
        { STEP_READ, RM3100_REG_MX, 9, 0, 0 },
    };
    return begin_op(dev, OP_OTHER, steps, 2, NULL, 0, timeoutMs);
}

RM3100_Status RM3100_DeInit(RM3100_HandleTypeDef *dev)
{
    if (dev == NULL)
        return RM3100_ERROR;
    if (dev->busy)
        return RM3100_BUSY;
    for (int i = 0; i < RM3100_MAX_DEVICES; i++) {
        if (s_devices[i] == dev)
            s_devices[i] = NULL;
    }
    return RM3100_OK;
}

/* =========================================================================
 * Public API — keep operations moving
 * ========================================================================= */

void RM3100_Process(RM3100_HandleTypeDef *dev)
{
    uint32_t saved;
    uint32_t now;
    uint8_t  phase;

    if (dev == NULL || !dev->busy)
        return;

    now = HAL_GetTick();

    /* Watchdog for a transfer that never completes (bus stuck). Done with
     * interrupts off so a completion cannot slip in between check and finish;
     * a completion arriving later finds the handle idle and is ignored. */
    RM3100_ENTER_CRITICAL(saved);
    phase = dev->phase;
    if ((phase == PHASE_XFER || phase == PHASE_STATUS) &&
        (now - dev->xferStart) > RM3100_HAL_TIMEOUT) {
        finish(dev, RM3100_TIMEOUT);
        phase = PHASE_IDLE;
    }
    RM3100_EXIT_CRITICAL(saved);

    if (phase != PHASE_WAIT)
        return;                           /* transfer in flight, or finished */

    /* From here no transfer is in flight, so no interrupt touches dev. */
    if ((now - dev->opStart) > dev->opTimeout) {
        finish(dev, RM3100_TIMEOUT);
        return;
    }

    const RM3100_Step *s = &dev->steps[dev->step];

    switch (s->type) {
    case STEP_WAIT_MS:
        if ((now - dev->waitStart) > s->ms)   /* '>' guarantees at least ms */
            advance(dev);
        break;

    case STEP_WAIT_DRDY:
        if (dev->drdyPort != NULL) {
            if (drdy_pin_high(dev))
                advance(dev);
        } else if ((now - dev->waitStart) >= RM3100_STATUS_POLL_MS) {
            poll_status(dev);
        }
        break;

    default:                              /* WRITE/READ refused with HAL_BUSY */
        start_step_transfer(dev);
        break;
    }
}

bool RM3100_I2C_TxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    RM3100_HandleTypeDef *dev = find_active(hi2c, false);
    if (dev == NULL)
        return false;

    advance(dev);                         /* write finished */
    return true;
}

bool RM3100_I2C_RxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    RM3100_HandleTypeDef *dev = find_active(hi2c, true);
    if (dev == NULL)
        return false;

    if (dev->phase == PHASE_STATUS) {
        if (dev->rxBuf[0] & RM3100_STATUS_DRDY)
            advance(dev);                 /* data ready: on to the read */
        else
            dev->phase = PHASE_WAIT;      /* poll again after RM3100_STATUS_POLL_MS */
    } else {
        RM3100_Status st = handle_read(dev);
        if (st == RM3100_OK)
            advance(dev);
        else
            finish(dev, st);
    }
    return true;
}

bool RM3100_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    RM3100_HandleTypeDef *dev = find_active(hi2c, true);
    if (dev == NULL)
        return false;

    finish(dev, RM3100_ERROR);            /* NACK, bus error, arbitration loss */
    return true;
}

/* =========================================================================
 * Public API — results
 * ========================================================================= */

bool RM3100_IsBusy(const RM3100_HandleTypeDef *dev)
{
    return (dev != NULL) && dev->busy;
}

RM3100_Status RM3100_GetResult(const RM3100_HandleTypeDef *dev)
{
    return (dev != NULL) ? dev->result : RM3100_ERROR;
}

bool RM3100_DataReady(const RM3100_HandleTypeDef *dev)
{
    return (dev != NULL) && dev->newData;
}

bool RM3100_GetData(RM3100_HandleTypeDef *dev, RM3100_Data *out)
{
    uint32_t saved;
    bool fresh;

    if (dev == NULL || out == NULL)
        return false;

    RM3100_ENTER_CRITICAL(saved);         /* data is written by the I2C callback */
    fresh = dev->newData;
    if (fresh) {
        *out = dev->data;
        dev->newData = false;
    }
    RM3100_EXIT_CRITICAL(saved);

    return fresh;
}

uint8_t RM3100_GetRevID(const RM3100_HandleTypeDef *dev)
{
    return (dev != NULL) ? dev->revid : 0;
}

float RM3100_ToMicroTesla(int32_t raw, uint16_t cycleCount)
{
    /*
     * From Table 3-1: CC=200 -> gain=75 LSB/uT
     * Gain scales linearly with cycle count:
     *   gain = cycleCount * (75 / 200) = cycleCount * 0.375
     */
    float gain = (float)cycleCount * 0.375f;
    return (float)raw / gain;
}
