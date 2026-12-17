#include "mpu_acq.h"
#include "app_config.h"
#include "mpu_logic.h"
#include "diag.h"
#include "hw.h"
#include <string.h>

#define RESET_WAIT_TICKS   ((MPU_RESET_WAIT_MS * 1000u + TICK_US - 1u) / TICK_US)
#define CYC_PER_US         (SystemCoreClock / 1000000u)

enum { B_IDLE = 0, B_COUNT, B_RECOUNT, B_DATA, B_DONE };

typedef struct {
    i2c_bus_t *bus;
    uint8_t  ndev, dev[4];       /* индексы g_mpu[] на этой шине, в порядке опроса */
    uint8_t  pos;                /* текущий датчик (индекс в dev[]) */
    uint8_t  step;               /* B_* */
    uint8_t  take;               /* пакетов в текущем чтении FIFO */
    uint8_t  cnt[2];
    uint16_t count;              /* последний FIFO_COUNT текущего датчика */
    uint8_t  pkt[MPU_MAX_PKTS_PER_TICK * MPU_PACKET_LEN];
} bus_ctx_t;

static bus_ctx_t   s_bc[2];
static uint8_t     s_nbus;
static mpu_cycle_t s_cyc;
static volatile bool s_active;
static uint32_t    s_t0;         /* DWT в начале цикла */
static uint32_t    s_dev_t0[4];
static uint32_t    s_overruns;

void mpu_acq_init(void)
{
    memset(s_bc, 0, sizeof s_bc);
    s_nbus = 0;
    for (uint8_t id = 1; id <= 2; id++) {
        bus_ctx_t *c = &s_bc[s_nbus];
        c->bus = i2cb_get(id);
        for (uint8_t i = 0; i < 4; i++) {
            if (g_mpu[i].bus == c->bus) {
                c->dev[c->ndev++] = i;
            }
        }
        if (c->ndev) {
            s_nbus++;
        }
    }
    s_active = false;
}

bool mpu_acq_active(void)                 { return s_active; }
const mpu_cycle_t *mpu_acq_result(void)   { return &s_cyc; }
uint32_t mpu_acq_overruns(void)           { return s_overruns; }
void mpu_acq_reset_stats(void)            { s_overruns = 0; }

static void mark_failed(uint8_t i, uint8_t code, uint8_t stage, uint16_t count)
{
    mpu_dev_t *d = &g_mpu[i];
    d->state = MS_FAILED;
    d->fault = code;
    d->rst_wait = 0;
    d->revive_tick = MPU_REVIVE_TICKS;
    diag_mpu_fail(i, code, stage, (stage == DS_RESET) ? mpu_reset_last_step() : 0u, count);
}

static void dev_end(bus_ctx_t *c, uint8_t i, mpu_poll_t r)
{
    s_cyc.res[i] = (uint8_t)r;
    s_cyc.poll_us[i] = (uint32_t)(DWT->CYCCNT - s_dev_t0[i]) / CYC_PER_US;
    if (r != MP_NEW) {
        memset(&s_cyc.s[i], 0, sizeof s_cyc.s[i]);
    }
    if (r == MP_FAIL) {
        s_cyc.npk[i] = 0;
    }
    c->pos++;
    c->step = B_IDLE;
}

/* Отказавший датчик периодически пробуется снова, остальные продолжают писаться (ФТ-1.7).
 * Успешная попытка запускает первую фазу сброса FIFO; вторая — через RESET_WAIT_TICKS тиков в dev_start(). */
static void revive(uint8_t i)
{
    mpu_dev_t *d = &g_mpu[i];
    if (d->fault != MF_BUS && d->fault != MF_DESYNC) {
        return;                                  /* постоянные отказы (тип, DMP) — только по команде 'r' */
    }
    if (d->revive_tick > 0u) {
        d->revive_tick--;
        return;
    }
    uint8_t who = 0;
    bool who_ok = i2cb_read(d->bus, d->addr, MPU_R_WHO_AM_I, &who, 1);
    bool match = who_ok && who == d->who;
    uint32_t regs = 0;
    uint8_t rv = 0;
    if (match) {
        mpu_diag_probe(d, &regs, &rv);           /* состояние регистров ДО сброса: не сбросился ли датчик */
    }
    bool alive = match && mpu_reset_begin(d);
    diag_mpu_revive(i, alive ? DV_OK : !who_ok ? DV_NO_WHO : !match ? DV_BAD_WHO : DV_RESET_FAIL, who,
                    match ? mpu_reset_last_step() : 0u, regs, rv);
    if (alive) {
        d->state = MS_OK;
        d->rst_wait = RESET_WAIT_TICKS;
        d->c_fiforst++;
    } else {
        d->revive_tick = MPU_REVIVE_TICKS;
    }
}

static void start_reset(bus_ctx_t *c, uint8_t i, uint8_t reason)
{
    mpu_dev_t *d = &g_mpu[i];
    d->c_fiforst++;
    d->c_dropped += c->count / MPU_PACKET_LEN;
    uint32_t t = DWT->CYCCNT;
    bool ok = mpu_reset_begin(d);
    uint32_t us = (uint32_t)(DWT->CYCCNT - t) / CYC_PER_US;
    diag_fifo_reset(i, reason, ok, mpu_reset_last_step(), c->count, d->fifo_cap, us, d->c_fiforst);
    if (!ok) {
        d->c_buserr++;
        mark_failed(i, MF_BUS, DS_RESET, c->count);
        dev_end(c, i, MP_FAIL);
        return;
    }
    d->rst_wait = RESET_WAIT_TICKS;
    dev_end(c, i, MP_EMPTY);                     /* на этом тике достоверного пакета нет */
}

/* Начать обслуживание текущего датчика шины. true — запущен обмен DMA (ждём), false — датчик уже обслужен. */
static bool dev_start(bus_ctx_t *c)
{
    uint8_t i = c->dev[c->pos];
    mpu_dev_t *d = &g_mpu[i];
    s_dev_t0[i] = DWT->CYCCNT;

    if (d->state == MS_ABSENT) {
        dev_end(c, i, MP_FAIL);
        return false;
    }
    if (d->state == MS_FAILED) {
        revive(i);
        dev_end(c, i, MP_FAIL);
        return false;
    }
    if (d->rst_wait) {                           /* идёт сброс FIFO: ждём паузу, затем вторая фаза */
        if (--d->rst_wait == 0u && !mpu_reset_end(d)) {
            d->c_buserr++;
            mark_failed(i, MF_BUS, DS_RESET, 0xFFFFu);
            dev_end(c, i, MP_FAIL);
            return false;
        }
        dev_end(c, i, MP_EMPTY);
        return false;
    }
    if (!i2cb_read_start(c->bus, d->addr, MPU_R_FIFO_COUNT_H, c->cnt, 2)) {   /* H первым: защёлкивает оба */
        d->c_buserr++;
        mark_failed(i, MF_BUS, DS_COUNT, 0xFFFFu);
        dev_end(c, i, MP_FAIL);
        return false;
    }
    c->step = B_COUNT;
    return true;
}

/* Обмен DMA завершён: решить, что дальше. Либо запускает следующий обмен (c->step меняется), либо dev_end(). */
static void on_done(bus_ctx_t *c, bool ok)
{
    uint8_t i = c->dev[c->pos];
    mpu_dev_t *d = &g_mpu[i];

    if (!ok) {
        uint8_t stage = (c->step == B_DATA) ? DS_FIFO_READ : (c->step == B_RECOUNT) ? DS_COUNT_RECHECK : DS_COUNT;
        d->c_buserr++;
        mark_failed(i, MF_BUS, stage, (c->step == B_DATA) ? c->count : 0xFFFFu);
        dev_end(c, i, MP_FAIL);
        return;
    }

    if (c->step == B_COUNT || c->step == B_RECOUNT) {
        c->count = (uint16_t)((((uint16_t)c->cnt[0] << 8) | c->cnt[1]) & 0x1FFFu);
        fifo_plan_t p = mpu_fifo_plan(c->count, d->fifo_cap, c->step == B_RECOUNT);
#if !MPU_RECHECK_PARTIAL
        if (p.act == FP_RECHECK) {
            p.act = FP_RESET_DESYNC;
        }
#endif
        switch (p.act) {
        case FP_RECHECK:
            d->c_partial++;
            if (i2cb_read_start(c->bus, d->addr, MPU_R_FIFO_COUNT_H, c->cnt, 2)) {
                c->step = B_RECOUNT;
                return;
            }
            d->c_buserr++;
            mark_failed(i, MF_BUS, DS_COUNT_RECHECK, 0xFFFFu);
            dev_end(c, i, MP_FAIL);
            return;
        case FP_EMPTY:
            d->c_empty++;
            dev_end(c, i, MP_EMPTY);
            return;
        case FP_RESET_OVERFLOW:
            start_reset(c, i, DR_OVERFLOW);
            return;
        case FP_RESET_DESYNC:
            start_reset(c, i, DR_DESYNC);
            return;
        case FP_READ:
        default:
            break;
        }
        uint16_t n = p.n_pkts;
        c->take = (uint8_t)((n > MPU_MAX_PKTS_PER_TICK) ? MPU_MAX_PKTS_PER_TICK : n);
        uint16_t left = (uint16_t)(n - c->take);   /* остаток прочитается на следующих тиках */
        s_cyc.npk[i] = (uint8_t)(c->take | ((left > 15u ? 15u : left) << 4));
        if (i2cb_read_start(c->bus, d->addr, MPU_R_FIFO_R_W, c->pkt, (uint16_t)(c->take * MPU_PACKET_LEN))) {
            c->step = B_DATA;
            return;
        }
        d->c_buserr++;
        mark_failed(i, MF_BUS, DS_FIFO_READ, c->count);
        dev_end(c, i, MP_FAIL);
        return;
    }

    /* B_DATA: в кадр идёт самый новый из прочитанных пакетов (ФТ-1.2) */
    mpu_sample_t *s = &s_cyc.s[i];
    mpu_parse_packet(&c->pkt[(uint32_t)(c->take - 1u) * MPU_PACKET_LEN], s);
    d->c_pkts += c->take;
    d->c_dropped += (uint32_t)(c->take - 1u);
    if (!mpu_quat_plausible(s)) {
        bool zero = (s->q[0] | s->q[1] | s->q[2] | s->q[3]) == 0;
        if (zero) {                              /* DMP ещё не выдал кватернион (первые пакеты после старта) */
            dev_end(c, i, MP_EMPTY);
            return;
        }
        /* |q| далеко от 1: пакет собран со сдвигом (FIFO рассинхронизирован, хотя остаток кратен 28) */
        d->c_badq++;
        start_reset(c, i, DR_BADQUAT);
        return;
    }
    s_cyc.valid |= (uint8_t)(1u << i);
    dev_end(c, i, MP_NEW);
}

static void bus_run(bus_ctx_t *c)
{
    while (c->step != B_DONE) {
        if (c->step == B_IDLE) {
            if (c->pos >= c->ndev) {
                c->step = B_DONE;
                return;
            }
            if (!dev_start(c)) {
                continue;                        /* датчик обслужен без обмена DMA — следующий */
            }
        }
        i2c_ares_t r = i2cb_async_result(c->bus);
        if (r == A_BUSY) {
            return;                              /* разбудит завершение DMA */
        }
        on_done(c, r == A_OK);
    }
}

void mpu_acq_begin(void)
{
    memset(&s_cyc, 0, sizeof s_cyc);
    s_t0 = DWT->CYCCNT;
    for (uint8_t b = 0; b < s_nbus; b++) {
        s_bc[b].pos = 0;
        s_bc[b].step = B_IDLE;
    }
    s_active = true;
}

bool mpu_acq_service(void)
{
    if (!s_active) {
        return false;
    }
    bool done = true;
    for (uint8_t b = 0; b < s_nbus; b++) {
        bus_run(&s_bc[b]);
        if (s_bc[b].step != B_DONE) {
            done = false;
        }
    }
    if (done) {
        s_cyc.cycle_us = (uint32_t)(DWT->CYCCNT - s_t0) / CYC_PER_US;
        s_active = false;
        return true;
    }
    return false;
}

void mpu_acq_force_finish(void)
{
    if (!s_active) {
        return;
    }
    for (uint8_t b = 0; b < s_nbus; b++) {
        bus_ctx_t *c = &s_bc[b];
        if (c->step == B_DONE) {
            continue;
        }
        if (c->step != B_IDLE && c->pos < c->ndev) {
            /* Обмен не уложился в тик: прервать. Датчик отказавшим не помечается: если шина действительно
             * зависла, это покажет следующий обмен; прерванное чтение FIFO выявит проверка остатка (сброс FIFO). */
            i2cb_async_abort(c->bus);
            uint8_t i = c->dev[c->pos];
            g_mpu[i].c_buserr++;
            dev_end(c, i, MP_EMPTY);
        }
        for (; c->pos < c->ndev; c->pos++) {     /* не обслуженные в этом тике */
            uint8_t i = c->dev[c->pos];
            s_cyc.res[i] = (g_mpu[i].state == MS_OK) ? MP_EMPTY : MP_FAIL;
            memset(&s_cyc.s[i], 0, sizeof s_cyc.s[i]);
        }
        c->step = B_DONE;
    }
    s_overruns++;
    s_cyc.forced = true;
    s_cyc.cycle_us = (uint32_t)(DWT->CYCCNT - s_t0) / CYC_PER_US;
    s_active = false;
}
