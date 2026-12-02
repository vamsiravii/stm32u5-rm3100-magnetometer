/**
 * @file    rm3100_test.c
 * @brief   RM3100 test routines — output via STM32CubeIDE Live Expressions
 *
 * The tests use the non-blocking driver and run as a small state machine,
 * so they can share the main loop with other work:
 *
 *     RM3100_Test_Start(&hi2c1, RM3100_I2C_ADDR_00);   // once, after MX_I2C1_Init()
 *     while (1) {
 *         RM3100_Test_Process();                         // every pass, returns at once
 *         ... other work ...
 *     }
 *
 * RM3100_Test_RunAll() still exists for bring-up: it does the same but
 * loops until the tests finish (~1.7 s), so it blocks the caller.
 *
 * HOW TO USE LIVE EXPRESSIONS:
 *   1. Open STM32CubeIDE and start a debug session.
 *   2. Go to Window -> Show View -> Live Expressions.
 *   3. Click "Add new expression" and add each variable below:
 *        test_status
 *        single.x_raw      single.y_raw      single.z_raw
 *        single.x_ut       single.y_ut       single.z_ut
 *        cont.x_raw        cont.y_raw        cont.z_raw
 *        cont.x_ut         cont.y_ut         cont.z_ut
 *        cont.sample_count
 *        cmp.raw_value     cmp.ut_value      cmp.cycle_count
 *   4. Set Live Expressions to refresh automatically (click the clock icon).
 */

#include "rm3100_test.h"
#include "rm3100.h"

/* =========================================================================
 * All test state is in volatile globals so Live Expressions can see them
 * while the MCU is running — no breakpoint needed.
 * ========================================================================= */

/* Overall test result — watch this first */
volatile char test_status[32] = "NOT STARTED";

/* --- Test 1: Single-shot ------------------------------------------------ */
typedef struct {
    volatile int32_t x_raw;
    volatile int32_t y_raw;
    volatile int32_t z_raw;
    volatile float   x_ut;
    volatile float   y_ut;
    volatile float   z_ut;
    volatile char    result[16];
} SingleShotResult;

volatile SingleShotResult single = {0};

/* --- Test 2: Continuous mode -------------------------------------------- */
typedef struct {
    volatile int32_t x_raw;
    volatile int32_t y_raw;
    volatile int32_t z_raw;
    volatile float   x_ut;
    volatile float   y_ut;
    volatile float   z_ut;
    volatile uint32_t sample_count;   /* watch this increment in real-time */
    volatile char    result[16];
} ContinuousResult;

volatile ContinuousResult cont = {0};

/* --- Test 3: Raw vs microtesla comparison ------------------------------- */
typedef struct {
    volatile int32_t raw_value;    /* raw count from sensor          */
    volatile float   ut_value;     /* same reading in microtesla     */
    volatile uint16_t cycle_count; /* which CC was used              */
    volatile float   expected_gain;/* cycleCount * 0.375             */
} ComparisonResult;

volatile ComparisonResult cmp = {0};

/* =========================================================================
 * Internal state
 * ========================================================================= */

/* Driver handle — DRDY not wired, driver polls STATUS register */
static RM3100_HandleTypeDef rm;

#define CONT_SAMPLES        50U    /* samples in the continuous test      */
#define CONT_SAMPLE_TIMEOUT 200U   /* ms to wait for each sample          */
#define PAUSE_MS            100U   /* gap between tests                   */

typedef enum {
    T_IDLE = 0,
    T_INIT,          /* waiting for RM3100_Init                           */
    T_SET_CC,        /* waiting for RM3100_SetCycleCount                  */
    T_SINGLE,        /* waiting for test 1's measurement                  */
    T_PAUSE1,
    T_RAW_VS_UT,     /* waiting for test 3's measurement                  */
    T_PAUSE2,
    T_CMM_START,     /* waiting for RM3100_StartCMM                       */
    T_CMM_READ,      /* waiting for one continuous-mode sample            */
    T_CMM_STOP,      /* waiting for RM3100_StopCMM                        */
    T_DONE
} TestState;

static TestState state = T_IDLE;
static uint32_t  pause_start;

/* =========================================================================
 * Helper: write a short string into a volatile char array
 * (can't use strcpy directly on volatile)
 * ========================================================================= */
static void set_str(volatile char *dst, const char *src, uint8_t maxlen)
{
    uint8_t i = 0;
    while (src[i] && i < (maxlen - 1)) {
        dst[i] = src[i];
        i++;
    }
    dst[i] = '\0';
}

/* Result text for a finished measurement. */
static const char *result_text(RM3100_Status st)
{
    if (st == RM3100_OK)      return "PASS";
    if (st == RM3100_TIMEOUT) return "TIMEOUT";
    return "FAIL";
}

/* Start the continuous test's next sample, or stop CMM after the last. */
static void cont_next(void)
{
    if (cont.sample_count < CONT_SAMPLES) {
        (void)RM3100_StartRead(&rm, CONT_SAMPLE_TIMEOUT);
        state = T_CMM_READ;
    } else {
        set_str(cont.result, "PASS", sizeof(cont.result));
        (void)RM3100_StopCMM(&rm);
        state = T_CMM_STOP;
    }
}

/* =========================================================================
 * Public entry points
 * ========================================================================= */

/**
 * Start the tests. Returns at once; RM3100_Test_Process() runs them.
 *
 * Test 1 — single-shot read: one measurement as raw counts and µT. A
 *          healthy Earth-field reading is roughly 25–65 µT on at least one
 *          axis, depending on orientation.
 * Test 3 — raw vs microtesla: one reading with the gain used, so
 *          ut_value = raw_value / expected_gain can be checked by hand
 *          (75 LSB/µT at CC=200).
 * Test 2 — continuous mode: CMM at ~37 Hz, 50 samples; cont.sample_count
 *          should tick up roughly every 27 ms.
 */
void RM3100_Test_Start(I2C_HandleTypeDef *hi2c, uint8_t i2cAddr)
{
    /* Set up the handle — no DRDY pin, poll STATUS register instead */
    rm.hi2c      = hi2c;
    rm.i2cAddr   = i2cAddr;
    rm.drdyPort  = NULL;   /* not wired — the driver polls the STATUS reg */
    rm.drdyPin   = 0;

    cont.sample_count = 0;

    if (RM3100_Init(&rm) != RM3100_OK) {
        set_str(test_status, "INIT FAILED", sizeof(test_status));
        state = T_DONE;
        return;
    }
    set_str(test_status, "INIT...", sizeof(test_status));
    state = T_INIT;
}

/**
 * Advance the tests. Call on every main-loop pass; never waits.
 * Returns true once all tests have finished (or init failed).
 */
bool RM3100_Test_Process(void)
{
    RM3100_Data data;

    RM3100_Process(&rm);

    if (state == T_DONE || state == T_IDLE)
        return state == T_DONE;

    /* Timed pauses between tests */
    if (state == T_PAUSE1 || state == T_PAUSE2) {
        if ((HAL_GetTick() - pause_start) < PAUSE_MS)
            return false;
        if (state == T_PAUSE1) {
            set_str(test_status, "RAW VS UT...", sizeof(test_status));
            (void)RM3100_StartSingleMeasurement(&rm);
            state = T_RAW_VS_UT;
        } else {
            set_str(test_status, "CONTINUOUS...", sizeof(test_status));
            (void)RM3100_StartCMM(&rm, RM3100_TMRC_37HZ);
            state = T_CMM_START;
        }
        return false;
    }

    if (RM3100_IsBusy(&rm))
        return false;                     /* current operation still running */

    RM3100_Status st = RM3100_GetResult(&rm);

    switch (state) {
    case T_INIT:
        /* If this fails, check I2CEN pin (must be HIGH), address, wiring */
        if (st != RM3100_OK) {
            set_str(test_status, "INIT FAILED", sizeof(test_status));
            state = T_DONE;
            break;
        }
        (void)RM3100_SetCycleCount(&rm, RM3100_CC_200);
        state = T_SET_CC;
        break;

    case T_SET_CC:
        set_str(test_status, "SINGLE SHOT...", sizeof(test_status));
        (void)RM3100_StartSingleMeasurement(&rm);
        state = T_SINGLE;
        break;

    case T_SINGLE:
        if (st == RM3100_OK && RM3100_GetData(&rm, &data)) {
            single.x_raw = data.x;
            single.y_raw = data.y;
            single.z_raw = data.z;
            single.x_ut  = RM3100_ToMicroTesla(data.x, RM3100_CC_200);
            single.y_ut  = RM3100_ToMicroTesla(data.y, RM3100_CC_200);
            single.z_ut  = RM3100_ToMicroTesla(data.z, RM3100_CC_200);
        }
        set_str(single.result, result_text(st), sizeof(single.result));
        pause_start = HAL_GetTick();
        state = T_PAUSE1;
        break;

    case T_RAW_VS_UT:
        if (st == RM3100_OK && RM3100_GetData(&rm, &data)) {
            /* X axis for the comparison (change to data.y or data.z if needed) */
            cmp.raw_value     = data.x;
            cmp.cycle_count   = RM3100_CC_200;
            cmp.expected_gain = (float)RM3100_CC_200 * 0.375f;   /* = 75.0 */
            cmp.ut_value      = RM3100_ToMicroTesla(data.x, RM3100_CC_200);
        }
        pause_start = HAL_GetTick();
        state = T_PAUSE2;
        break;

    case T_CMM_START:
        if (st != RM3100_OK) {
            set_str(cont.result, "START FAIL", sizeof(cont.result));
            set_str(test_status, "ALL DONE", sizeof(test_status));
            state = T_DONE;
            break;
        }
        cont_next();
        break;

    case T_CMM_READ:
        if (st == RM3100_OK && RM3100_GetData(&rm, &data)) {
            cont.x_raw = data.x;
            cont.y_raw = data.y;
            cont.z_raw = data.z;
            cont.x_ut  = RM3100_ToMicroTesla(data.x, RM3100_CC_200);
            cont.y_ut  = RM3100_ToMicroTesla(data.y, RM3100_CC_200);
            cont.z_ut  = RM3100_ToMicroTesla(data.z, RM3100_CC_200);
            cont.sample_count++;
            cont_next();
        } else {
            set_str(cont.result, result_text(st), sizeof(cont.result));
            (void)RM3100_StopCMM(&rm);
            state = T_CMM_STOP;
        }
        break;

    case T_CMM_STOP:
        set_str(test_status, "ALL DONE", sizeof(test_status));
        state = T_DONE;
        break;

    default:
        state = T_DONE;
        break;
    }

    return state == T_DONE;
}

/**
 * Run all tests to the end (~1.7 s). Blocking convenience for bring-up:
 * it loops on RM3100_Test_Process(), so nothing else in the main loop runs
 * meanwhile. Call from main() after MX_I2C1_Init().
 */
void RM3100_Test_RunAll(I2C_HandleTypeDef *hi2c, uint8_t i2cAddr)
{
    RM3100_Test_Start(hi2c, i2cAddr);
    while (!RM3100_Test_Process()) {
        /* tests run in the background; this loop only drives them */
    }
}
