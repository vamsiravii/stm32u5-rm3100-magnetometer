/* Host tests for the non-blocking RM3100 driver.
 *
 * Compiles the real Core/Src/rm3100.c, rm3100_hal_callbacks.c and
 * rm3100_test.c against a fake HAL (tests/mock) and a simulated RM3100:
 * registers, POLL conversions (~7 ms), continuous mode, STATUS/DRDY, and a
 * missing sensor. Interrupt-driven transfers are queued and completed by
 * the simulator, which then calls the HAL callbacks like the real
 * interrupt would. Any call to HAL_Delay or a blocking HAL I2C function
 * is counted and fails the run.
 *
 * Run: sh tests/run.sh
 */
#include "rm3100.h"
#include "rm3100_test.h"
#include <stdio.h>
#include <string.h>

/* ------------------------------------------------------------------------ */
/* Simulated hardware                                                        */
/* ------------------------------------------------------------------------ */
#define NBUS 2

typedef struct {
    int      present;
    uint8_t  addr;             /* 8-bit HAL address */
    uint8_t  regs[0x40];
    int      drdy;
    int      convPending;      /* POLL conversion running */
    int      convEnabled;      /* 0 = conversion never finishes */
    uint32_t convMs;
    uint32_t convDoneAt;
    int      cmm;
    uint32_t cmmNext;
    int32_t  sx, sy, sz;       /* sample loaded when a conversion completes */
    int      samplesTaken;
} Sim;

typedef struct {
    int       active;
    uint16_t  addr;
    uint8_t   reg;
    uint8_t  *buf;             /* driver's buffer: must stay valid until completion */
    uint16_t  len;
    int       isRead;
} Pending;

static Sim      sim[NBUS];
static Pending  pend[NBUS];
static int      busyRefusals[NBUS];
static uint32_t tick;
static int      autoMode;             /* harness test: time and completions run by themselves */
static uint32_t autoSub;
uint32_t        mock_primask;
static int      forbiddenCalls;
static int      statusReads[NBUS];
static uint32_t lastStatusTick[NBUS];
static uint32_t minStatusGap;
static int      xferCount[NBUS];
static I2C_HandleTypeDef h[NBUS] = { {0}, {1} };
static GPIO_TypeDef drdyPort = { 0 };
#define DRDY_PIN 0x0001U

static uint32_t cmm_period(uint8_t tmrc)
{
    return (tmrc == RM3100_TMRC_37HZ) ? 27U : 10U;
}

static void load_sample(Sim *s)
{
    int32_t v[3] = { s->sx, s->sy, s->sz };
    for (int a = 0; a < 3; a++) {
        uint32_t u = (uint32_t)v[a] & 0xFFFFFFu;
        s->regs[0x24 + 3 * a + 0] = (uint8_t)(u >> 16);
        s->regs[0x24 + 3 * a + 1] = (uint8_t)(u >> 8);
        s->regs[0x24 + 3 * a + 2] = (uint8_t)u;
    }
    s->drdy = 1;
    s->samplesTaken++;
}

static void sim_update(int bus)
{
    Sim *s = &sim[bus];
    if (s->convPending && s->convEnabled && tick >= s->convDoneAt) {
        s->convPending = 0;
        load_sample(s);
    }
    /* DRDM (CMM bits 3:2) = 01 or 10 raises DRDY; 00 only with an alarm,
     * 11 only on an alarm: the simulator has no alarm, so those never do. */
    uint8_t drdm = (uint8_t)((s->regs[0x01] >> 2) & 3U);
    if (s->cmm && tick >= s->cmmNext && (drdm == 1U || drdm == 2U)) {
        load_sample(s);
        s->cmmNext += cmm_period(s->regs[0x0B]);
    }
}

static void sim_reset(void)
{
    memset(sim, 0, sizeof(sim));
    memset(pend, 0, sizeof(pend));
    memset(busyRefusals, 0, sizeof(busyRefusals));
    memset(statusReads, 0, sizeof(statusReads));
    memset(xferCount, 0, sizeof(xferCount));
    for (int b = 0; b < NBUS; b++) {
        sim[b].present = 1;
        sim[b].addr = RM3100_I2C_ADDR_00;
        sim[b].regs[0x36] = 0x22;          /* REVID */
        sim[b].convEnabled = 1;
        sim[b].convMs = 7;
        sim[b].sx = 1234; sim[b].sy = -5678; sim[b].sz = -8388608;
    }
    tick = 1000; autoMode = 0; autoSub = 0; mock_primask = 0;
    minStatusGap = 0xFFFFFFFFu;
}

/* Finish the transfer pending on a bus, as the I2C interrupt would. */
static int sim_complete(int bus)
{
    if (!pend[bus].active)
        return 0;
    Pending p = pend[bus];
    pend[bus].active = 0;
    Sim *s = &sim[bus];

    if (!s->present || p.addr != s->addr) {
        HAL_I2C_ErrorCallback(&h[bus]);   /* NACK */
        return 1;
    }
    sim_update(bus);
    if (!p.isRead) {
        for (uint16_t i = 0; i < p.len; i++)
            s->regs[p.reg + i] = p.buf[i];
        if (p.reg == 0x00 && (p.buf[0] & 0x70)) {          /* POLL */
            s->convPending = 1; s->drdy = 0; s->convDoneAt = tick + s->convMs;
        }
        if (p.reg == 0x01) {                               /* CMM */
            s->cmm = (p.buf[0] & 1);
            s->cmmNext = tick + cmm_period(s->regs[0x0B]);
        }
        HAL_I2C_MemTxCpltCallback(&h[bus]);
    } else {
        for (uint16_t i = 0; i < p.len; i++) {
            uint8_t r = (uint8_t)(p.reg + i);
            p.buf[i] = (r == 0x34) ? (uint8_t)(s->drdy ? 0x80 : 0x00) : s->regs[r];
        }
        if (p.reg == 0x34) {
            if (statusReads[bus] > 0 && tick - lastStatusTick[bus] < minStatusGap)
                minStatusGap = tick - lastStatusTick[bus];
            statusReads[bus]++;
            lastStatusTick[bus] = tick;
        }
        if (p.reg == 0x24)
            s->drdy = 0;                                   /* reading clears DRDY */
        HAL_I2C_MemRxCpltCallback(&h[bus]);
    }
    return 1;
}

/* ---- fake HAL ---- */
static HAL_StatusTypeDef queue(I2C_HandleTypeDef *hi2c, uint16_t addr, uint16_t reg,
                               uint8_t *buf, uint16_t len, int isRead)
{
    int b = hi2c->bus;
    if (busyRefusals[b] > 0) { busyRefusals[b]--; return HAL_BUSY; }
    if (pend[b].active) return HAL_BUSY;
    pend[b] = (Pending){ 1, addr, (uint8_t)reg, buf, len, isRead };
    xferCount[b]++;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_I2C_Mem_Read_IT(I2C_HandleTypeDef *hi2c, uint16_t a, uint16_t r, uint16_t s, uint8_t *p, uint16_t n)
{ (void)s; return queue(hi2c, a, r, p, n, 1); }
HAL_StatusTypeDef HAL_I2C_Mem_Write_IT(I2C_HandleTypeDef *hi2c, uint16_t a, uint16_t r, uint16_t s, uint8_t *p, uint16_t n)
{ (void)s; return queue(hi2c, a, r, p, n, 0); }
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{ (void)port; (void)pin; sim_update(0); return sim[0].drdy ? GPIO_PIN_SET : GPIO_PIN_RESET; }
uint32_t HAL_GetTick(void)
{
    if (autoMode) {
        if ((++autoSub % 8U) == 0U) tick++;
        if (mock_primask == 0U) sim_complete(0);           /* interrupt fires */
    }
    return tick;
}
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *a, uint16_t b, uint16_t c, uint16_t d, uint8_t *e, uint16_t f, uint32_t g)
{ (void)a; (void)b; (void)c; (void)d; (void)e; (void)f; (void)g; forbiddenCalls++; return HAL_ERROR; }
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *a, uint16_t b, uint16_t c, uint16_t d, uint8_t *e, uint16_t f, uint32_t g)
{ (void)a; (void)b; (void)c; (void)d; (void)e; (void)f; (void)g; forbiddenCalls++; return HAL_ERROR; }
void HAL_Delay(uint32_t d) { (void)d; forbiddenCalls++; }

/* ------------------------------------------------------------------------ */
/* Test helpers                                                              */
/* ------------------------------------------------------------------------ */
static int fails, checks;
#define CHECK(c) do { checks++; if (!(c)) { fails++; printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); } } while (0)

/* Let time pass 1 ms at a time: completions fire, Process runs. */
static void run_ms(RM3100_HandleTypeDef *d, uint32_t ms)
{
    for (uint32_t i = 0; i < ms; i++) {
        for (int k = 0; k < 4 && sim_complete(d->hi2c->bus); k++) { }
        RM3100_Process(d);
        tick++;
    }
    for (int k = 0; k < 4 && sim_complete(d->hi2c->bus); k++) { }
    RM3100_Process(d);
}

static RM3100_Status run_to_end(RM3100_HandleTypeDef *d, uint32_t maxMs)
{
    for (uint32_t i = 0; i < maxMs && RM3100_IsBusy(d); i++)
        run_ms(d, 1);
    return RM3100_GetResult(d);
}

/* Handles are static, as in firmware: the driver keeps pointers to them. */
static RM3100_HandleTypeDef devA, devB;

static void new_dev(RM3100_HandleTypeDef *d, int bus, int withPin)
{
    (void)RM3100_DeInit(d);
    memset(d, 0, sizeof(*d));
    d->hi2c = &h[bus];
    d->i2cAddr = RM3100_I2C_ADDR_00;
    d->drdyPort = withPin ? &drdyPort : NULL;
    d->drdyPin = DRDY_PIN;
}

/* ------------------------------------------------------------------------ */
/* Tests                                                                     */
/* ------------------------------------------------------------------------ */
#undef a
#undef b
#undef d
static void test_init(void)
{
    RM3100_HandleTypeDef *pd = &devA;
#define d (*pd)
    sim_reset(); new_dev(&d, 0, 0);

    CHECK(RM3100_Init(&d) == RM3100_OK);
    CHECK(RM3100_IsBusy(&d) && RM3100_GetResult(&d) == RM3100_BUSY);
    CHECK(!pend[0].active);                               /* no bus traffic during power-up wait */
    CHECK(RM3100_Init(&d) == RM3100_BUSY);                /* second start refused */
    tick += 10; RM3100_Process(&d);
    CHECK(!pend[0].active);                               /* still waiting at exactly 10 ms */
    tick += 1; RM3100_Process(&d);
    CHECK(pend[0].active && pend[0].isRead && pend[0].reg == 0x36 && pend[0].len == 1);
    sim_complete(0);
    CHECK(!RM3100_IsBusy(&d) && RM3100_GetResult(&d) == RM3100_OK);
    CHECK(RM3100_GetRevID(&d) == 0x22);

    /* REVID 0x00 / 0xFF: no sensor */
    sim_reset(); new_dev(&d, 0, 0); sim[0].regs[0x36] = 0x00;
    RM3100_Init(&d); CHECK(run_to_end(&d, 30) == RM3100_ERROR);
    sim_reset(); new_dev(&d, 0, 0); sim[0].regs[0x36] = 0xFF;
    RM3100_Init(&d); CHECK(run_to_end(&d, 30) == RM3100_ERROR);

    /* Missing sensor: NACK -> error callback */
    sim_reset(); new_dev(&d, 0, 0); sim[0].present = 0;
    RM3100_Init(&d); CHECK(run_to_end(&d, 30) == RM3100_ERROR);

    /* Wrong address */
    sim_reset(); new_dev(&d, 0, 0); d.i2cAddr = RM3100_I2C_ADDR_11;
    RM3100_Init(&d); CHECK(run_to_end(&d, 30) == RM3100_ERROR);

    CHECK(RM3100_Init(NULL) == RM3100_ERROR);
    new_dev(&d, 0, 0); d.hi2c = NULL;
    CHECK(RM3100_Init(&d) == RM3100_ERROR);
}

#undef a
#undef b
#undef d
static void test_cycle_count_and_cmm(void)
{
    RM3100_HandleTypeDef *pd = &devA;
#define d (*pd)
    sim_reset(); new_dev(&d, 0, 0);

    CHECK(RM3100_SetCycleCount(&d, 200) == RM3100_OK);
    CHECK(pend[0].active && !pend[0].isRead && pend[0].reg == 0x04 && pend[0].len == 6);
    sim_complete(0);
    CHECK(RM3100_GetResult(&d) == RM3100_OK);
    const uint8_t cc200[6] = { 0x00, 0xC8, 0x00, 0xC8, 0x00, 0xC8 };
    CHECK(memcmp(&sim[0].regs[0x04], cc200, 6) == 0);

    RM3100_SetCycleCount(&d, 400); sim_complete(0);
    const uint8_t cc400[6] = { 0x01, 0x90, 0x01, 0x90, 0x01, 0x90 };
    CHECK(memcmp(&sim[0].regs[0x04], cc400, 6) == 0);

    /* StartCMM: TMRC first, CMM only after TMRC completes */
    CHECK(RM3100_StartCMM(&d, RM3100_TMRC_37HZ) == RM3100_OK);
    CHECK(pend[0].reg == 0x0B && !pend[0].isRead && pend[0].buf[0] == 0x96);
    sim_complete(0);
    CHECK(RM3100_IsBusy(&d));
    CHECK(pend[0].active && pend[0].reg == 0x01 && pend[0].buf[0] == 0x79);
    sim_complete(0);
    CHECK(!RM3100_IsBusy(&d) && RM3100_GetResult(&d) == RM3100_OK && sim[0].cmm == 1);

    CHECK(RM3100_StopCMM(&d) == RM3100_OK);
    CHECK(pend[0].reg == 0x01 && pend[0].buf[0] == 0x00);
    sim_complete(0);
    CHECK(RM3100_GetResult(&d) == RM3100_OK && sim[0].cmm == 0);
}

#undef a
#undef b
#undef d
static void test_single_polling(void)
{
    RM3100_HandleTypeDef *pd = &devA;
#define d (*pd)
    RM3100_Data out = { 0, 0, 0 };
    sim_reset(); new_dev(&d, 0, 0);
    uint32_t t0 = tick;

    CHECK(RM3100_StartSingleMeasurement(&d) == RM3100_OK);
    CHECK(pend[0].reg == 0x00 && pend[0].buf[0] == 0x70);
    sim_complete(0);                                     /* POLL written */
    CHECK(pend[0].active && pend[0].reg == 0x34);        /* first STATUS poll at once */
    sim_complete(0);                                     /* not ready yet */
    CHECK(!pend[0].active);
    RM3100_Process(&d);
    CHECK(!pend[0].active);                              /* next poll waits >= 1 ms */

    CHECK(run_to_end(&d, 30) == RM3100_OK);
    CHECK(tick - t0 >= 7 && tick - t0 <= 10);            /* ~7 ms conversion */
    CHECK(statusReads[0] >= 7 && minStatusGap >= RM3100_STATUS_POLL_MS);
    CHECK(RM3100_DataReady(&d));
    CHECK(RM3100_GetData(&d, &out));
    CHECK(out.x == 1234 && out.y == -5678 && out.z == -8388608);
    CHECK(!RM3100_DataReady(&d));
    CHECK(!RM3100_GetData(&d, &out));                    /* nothing new */

    /* Largest positive value */
    sim[0].sx = 8388607;
    RM3100_StartSingleMeasurement(&d); run_to_end(&d, 30);
    CHECK(RM3100_GetData(&d, &out) && out.x == 8388607);
}

#undef a
#undef b
#undef d
static void test_single_with_drdy_pin(void)
{
    RM3100_HandleTypeDef *pd = &devA;
#define d (*pd)
    RM3100_Data out;
    sim_reset(); new_dev(&d, 0, 1);

    RM3100_StartSingleMeasurement(&d);
    sim_complete(0);                                     /* POLL written; pin low */
    CHECK(!pend[0].active);
    CHECK(run_to_end(&d, 30) == RM3100_OK);
    CHECK(statusReads[0] == 0);                          /* pin used, no STATUS reads */
    CHECK(xferCount[0] == 2);                            /* POLL write + data read only */
    CHECK(RM3100_GetData(&d, &out) && out.y == -5678);
}

#undef a
#undef b
#undef d
static void test_single_timeout(void)
{
    RM3100_HandleTypeDef *pd = &devA;
#define d (*pd)
    sim_reset(); new_dev(&d, 0, 0); sim[0].convEnabled = 0;   /* never ready */
    uint32_t t0 = tick;

    RM3100_StartSingleMeasurement(&d);
    CHECK(run_to_end(&d, 200) == RM3100_TIMEOUT);
    CHECK(tick - t0 > RM3100_SINGLE_TIMEOUT_MS && tick - t0 <= RM3100_SINGLE_TIMEOUT_MS + 3);
    CHECK(!pend[0].active);
    CHECK(RM3100_StartSingleMeasurement(&d) == RM3100_OK);    /* usable again */
}

#undef a
#undef b
#undef d
static void test_cmm_reads(void)
{
    RM3100_HandleTypeDef *pd = &devA;
#define d (*pd)
    RM3100_Data out;
    sim_reset(); new_dev(&d, 0, 1);

    RM3100_StartCMM(&d, RM3100_TMRC_37HZ); run_to_end(&d, 10);
    int got = 0;
    for (int i = 0; i < 5; i++) {
        CHECK(RM3100_StartRead(&d, 100) == RM3100_OK);
        CHECK(run_to_end(&d, 100) == RM3100_OK);
        if (RM3100_GetData(&d, &out)) got++;
    }
    CHECK(got == 5);

    /* DRDY already high when StartRead is called: read starts at once */
    run_ms(&d, 30);                                      /* let a sample arrive */
    sim_update(0);
    CHECK(sim[0].drdy == 1);
    CHECK(RM3100_StartRead(&d, 100) == RM3100_OK);
    CHECK(pend[0].active && pend[0].reg == 0x24 && pend[0].len == 9);
    sim_complete(0);
    CHECK(RM3100_GetResult(&d) == RM3100_OK && RM3100_GetData(&d, &out));
}

#undef a
#undef b
#undef d
static void test_busy_bus_retry(void)
{
    RM3100_HandleTypeDef *pd = &devA;
#define d (*pd)
    sim_reset(); new_dev(&d, 0, 0);
    busyRefusals[0] = 2;                                 /* bus in use by someone else */

    CHECK(RM3100_ReadRevID(&d) == RM3100_OK);            /* accepted, retry pending */
    CHECK(RM3100_IsBusy(&d) && !pend[0].active);
    RM3100_Process(&d); CHECK(!pend[0].active);          /* refused again */
    RM3100_Process(&d); CHECK(pend[0].active);           /* now started */
    sim_complete(0);
    CHECK(RM3100_GetResult(&d) == RM3100_OK && RM3100_GetRevID(&d) == 0x22);
}

#undef a
#undef b
#undef d
static void test_stuck_transfer_watchdog(void)
{
    RM3100_HandleTypeDef *pd = &devA;
#define d (*pd)
    sim_reset(); new_dev(&d, 0, 0);

    RM3100_ReadRevID(&d);
    CHECK(pend[0].active);
    tick += RM3100_HAL_TIMEOUT; RM3100_Process(&d);
    CHECK(RM3100_IsBusy(&d));
    tick += 1; RM3100_Process(&d);
    CHECK(!RM3100_IsBusy(&d) && RM3100_GetResult(&d) == RM3100_TIMEOUT);
    /* the late completion is not taken as this handle's */
    pend[0].active = 0;
    CHECK(RM3100_I2C_RxCpltCallback(&h[0]) == false);
    CHECK(RM3100_GetResult(&d) == RM3100_TIMEOUT);
}

#undef a
#undef b
#undef d
static void test_error_callback_and_dispatch(void)
{
    RM3100_HandleTypeDef *pa = &devA, *pb = &devB;
#define a (*pa)
#define b (*pb)
    sim_reset(); new_dev(&a, 0, 0); new_dev(&b, 1, 0);

    /* error during a STATUS poll */
    RM3100_StartSingleMeasurement(&a);
    sim_complete(0);
    CHECK(pend[0].reg == 0x34);
    pend[0].active = 0;
    CHECK(RM3100_I2C_ErrorCallback(&h[0]) == true);
    CHECK(RM3100_GetResult(&a) == RM3100_ERROR && !RM3100_IsBusy(&a));

    /* two sensors on two buses, completions routed by bus */
    RM3100_ReadRevID(&a);
    RM3100_ReadRevID(&b);
    sim[1].regs[0x36] = 0x33;
    sim_complete(1);
    CHECK(!RM3100_IsBusy(&b) && RM3100_GetRevID(&b) == 0x33);
    CHECK(RM3100_IsBusy(&a));
    sim_complete(0);
    CHECK(!RM3100_IsBusy(&a) && RM3100_GetRevID(&a) == 0x22);

    /* nothing in flight: callbacks are not claimed */
    CHECK(RM3100_I2C_TxCpltCallback(&h[0]) == false);
    CHECK(RM3100_I2C_RxCpltCallback(&h[1]) == false);
    CHECK(RM3100_I2C_ErrorCallback(&h[0]) == false);
}

#undef a
#undef b
#undef d
static void test_conversion(void)
{
    CHECK(RM3100_ToMicroTesla(75, 200) == 1.0f);
    CHECK(RM3100_ToMicroTesla(-150, 200) == -2.0f);
    CHECK(RM3100_ToMicroTesla(375, 100) == 10.0f);
}

/* The bring-up test suite, run through the real rm3100_test.c */
extern volatile char test_status[32];
extern volatile struct { volatile int32_t x_raw, y_raw, z_raw; volatile float x_ut, y_ut, z_ut; volatile char result[16]; } single;
extern volatile struct { volatile int32_t x_raw, y_raw, z_raw; volatile float x_ut, y_ut, z_ut; volatile uint32_t sample_count; volatile char result[16]; } cont;
extern volatile struct { volatile int32_t raw_value; volatile float ut_value; volatile uint16_t cycle_count; volatile float expected_gain; } cmp;

#undef a
#undef b
#undef d
static void test_harness(void)
{
    sim_reset();
    autoMode = 1;
    uint32_t t0 = tick;
    RM3100_Test_RunAll(&h[0], RM3100_I2C_ADDR_00);
    uint32_t elapsed = tick - t0;
    autoMode = 0;

    CHECK(strcmp((const char *)test_status, "ALL DONE") == 0);
    CHECK(strcmp((const char *)single.result, "PASS") == 0);
    CHECK(single.x_raw == 1234 && single.z_raw == -8388608);
    CHECK(cmp.raw_value == 1234 && cmp.expected_gain == 75.0f);
    CHECK(cont.sample_count == 50);
    CHECK(strcmp((const char *)cont.result, "PASS") == 0);
    CHECK(sim[0].cmm == 0);                              /* CMM stopped at the end */
    printf("  harness: ALL DONE, 50 continuous samples, %u ms simulated\n", (unsigned)elapsed);

    /* Missing sensor: harness reports INIT FAILED */
    sim_reset(); sim[0].present = 0; autoMode = 1;
    RM3100_Test_RunAll(&h[0], RM3100_I2C_ADDR_00);
    autoMode = 0;
    CHECK(strcmp((const char *)test_status, "INIT FAILED") == 0);
}

#undef a
#undef b
#undef d
static void test_deinit(void)
{
    sim_reset(); new_dev(&devA, 0, 0);
    CHECK(RM3100_ReadRevID(&devA) == RM3100_OK);
    CHECK(RM3100_DeInit(&devA) == RM3100_BUSY);           /* running: refused */
    sim_complete(0);
    CHECK(RM3100_DeInit(&devA) == RM3100_OK);
    CHECK(RM3100_I2C_RxCpltCallback(&h[0]) == false);
    CHECK(RM3100_DeInit(NULL) == RM3100_ERROR);
}

int main(void)
{
    test_init();
    test_cycle_count_and_cmm();
    test_single_polling();
    test_single_with_drdy_pin();
    test_single_timeout();
    test_cmm_reads();
    test_busy_bus_retry();
    test_stuck_transfer_watchdog();
    test_error_callback_and_dispatch();
    test_conversion();
    test_harness();
    test_deinit();
    CHECK(forbiddenCalls == 0);
    printf("  blocking HAL calls made by the driver and harness: %d\n", forbiddenCalls);
    printf("%d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
