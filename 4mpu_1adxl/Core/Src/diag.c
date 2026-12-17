#include "diag.h"
#include "app_config.h"
#include "hw.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>

diag_stats_t g_diag;

enum { EV_I2C_ERR = 1, EV_I2C_BUSY, EV_MPU_FAIL, EV_MPU_REVIVE, EV_FIFO_RESET, EV_SILENCE, EV_SILENCE_END,
       EV_TICK_LONG };

typedef struct {
    uint32_t t_ms;                       /* HAL_GetTick(): мс с включения */
    uint8_t  kind, who;
    uint8_t  a8, b8, c8, d8;
    uint16_t a16, b16, c16, d16;
    uint32_t a32;
} diag_ev_t;                             /* 24 байта */

static diag_ev_t s_ring[DIAG_RING_N];
static volatile uint32_t s_head, s_tail;                 /* head пишет источник, tail — главный цикл */
static uint32_t s_reported_dropped;

static uint32_t s_fail_ms[4];                            /* когда датчик получил отказ */
static uint16_t s_attempts[4];                           /* попыток оживления с момента отказа */
static uint32_t s_silent[4];                             /* подряд тиков без нового пакета */
static uint8_t  s_silent_on[4];
static uint32_t s_silence_start_ms[4];

static diag_ev_t mk(uint8_t kind, uint8_t who)
{
    diag_ev_t e;
    memset(&e, 0, sizeof e);
    e.t_ms = HAL_GetTick();
    e.kind = kind;
    e.who = who;
    return e;
}

static uint16_t sat16(uint32_t v) { return (v > 0xFFFFu) ? 0xFFFFu : (uint16_t)v; }

static void push(const diag_ev_t *e)
{
    if (!DIAG_MPU_LOG) {
        return;
    }
    uint32_t h = s_head;
    if ((uint32_t)(h - s_tail) >= DIAG_RING_N) {
        g_diag.log_dropped++;
        return;
    }
    s_ring[h % DIAG_RING_N] = *e;
    __DMB();
    s_head = h + 1u;
}

void diag_reset_stats(void)
{
    memset(&g_diag, 0, sizeof g_diag);
    s_reported_dropped = 0;
}

void diag_i2c_snap(const i2c_bus_t *b, diag_i2c_snap_t *s)
{
    I2C_TypeDef *i = b->h->Instance;
    s->sr1 = (uint16_t)i->SR1;
    s->sr2 = (uint16_t)i->SR2;
    s->err = (uint16_t)HAL_I2C_GetError(b->h);
    s->state = (uint8_t)HAL_I2C_GetState(b->h);
    s->sda = (HAL_GPIO_ReadPin(b->port, b->sda_pin) == GPIO_PIN_SET) ? 1u : 0u;
    s->scl = (HAL_GPIO_ReadPin(b->port, b->scl_pin) == GPIO_PIN_SET) ? 1u : 0u;
}

void diag_i2c_error(uint8_t bus, uint8_t addr7, uint8_t reg, uint16_t n, bool wr, uint8_t hal_st,
                    const diag_i2c_snap_t *s, uint32_t dur_us, uint8_t recover)
{
    diag_ev_t e = mk(EV_I2C_ERR, bus);
    e.a8 = addr7;
    e.b8 = hal_st;
    e.c8 = (uint8_t)((wr ? 1u : 0u) | (s->sda << 1) | (s->scl << 2) | ((recover & 3u) << 3));
    e.d8 = s->state;
    e.a16 = (uint16_t)(reg | ((n > 255u ? 255u : n) << 8));
    e.b16 = s->err;
    e.c16 = s->sr1;
    e.d16 = s->sr2;
    e.a32 = dur_us;
    push(&e);
}

void diag_i2c_busy(uint8_t bus, const diag_i2c_snap_t *s, uint8_t recover, bool still_busy)
{
    diag_ev_t e = mk(EV_I2C_BUSY, bus);
    e.a8 = s->sda;
    e.b8 = s->scl;
    e.c8 = recover;
    e.d8 = still_busy ? 1u : 0u;
    push(&e);
}

void diag_mpu_fail(uint8_t idx, uint8_t fault, uint8_t stage, uint8_t step, uint16_t count)
{
    if (idx > 3u) {
        return;
    }
    g_diag.deaths[idx]++;
    g_diag.last_fault[idx] = fault;
    g_diag.last_stage[idx] = stage;
    s_fail_ms[idx] = HAL_GetTick();
    s_attempts[idx] = 0;
    uint8_t alive = 0;
    for (int i = 0; i < 4; i++) {
        if (g_mpu[i].state == MS_OK) {
            alive |= (uint8_t)(1u << i);
        }
    }
    diag_ev_t e = mk(EV_MPU_FAIL, idx);
    e.a8 = fault;
    e.b8 = stage;
    e.c8 = step;
    e.d8 = alive;
    e.a16 = count;
    e.b16 = (uint16_t)(g_mpu[idx].bus->id | ((uint16_t)g_mpu[idx].addr << 8));
    e.a32 = g_mpu[idx].c_buserr;
    push(&e);
}

void diag_mpu_revive(uint8_t idx, uint8_t result, uint8_t who, uint8_t step, uint32_t regs, uint8_t regs_valid)
{
    if (idx > 3u) {
        return;
    }
    uint32_t dead = HAL_GetTick() - s_fail_ms[idx];
    s_attempts[idx]++;
    if (result == DV_OK) {
        g_diag.revives[idx]++;
        g_diag.dead_ms_total[idx] += dead;
        if (dead > g_diag.dead_ms_max[idx]) {
            g_diag.dead_ms_max[idx] = dead;
        }
    } else {
        g_diag.revive_fail[idx]++;
    }
    diag_ev_t e = mk(EV_MPU_REVIVE, idx);
    e.a8 = result;
    e.b8 = who;
    e.c8 = step;
    e.d8 = regs_valid;
    e.a16 = s_attempts[idx];
    e.b16 = sat16(dead);
    e.a32 = regs;
    push(&e);
    if (result == DV_OK) {
        s_attempts[idx] = 0;
    }
}

void diag_fifo_reset(uint8_t idx, uint8_t reason, bool ok, uint8_t step, uint16_t count, uint16_t cap,
                     uint32_t dur_us, uint32_t total_resets)
{
    if (idx > 3u) {
        return;
    }
    if (reason == DR_OVERFLOW) g_diag.reset_ovf[idx]++;
    else if (reason == DR_DESYNC) g_diag.reset_desync[idx]++;
    else if (reason == DR_BADQUAT) g_diag.reset_badq[idx]++;
    else g_diag.reset_recheck[idx]++;
    diag_ev_t e = mk(EV_FIFO_RESET, idx);
    e.a8 = reason;
    e.b8 = ok ? 1u : 0u;
    e.c8 = step;
    e.a16 = count;
    e.b16 = cap;
    e.c16 = sat16(dur_us);
    e.a32 = total_resets;
    push(&e);
}

bool diag_poll(uint8_t idx, mpu_poll_t r, uint32_t poll_us)
{
    if (idx > 3u) {
        return false;
    }
    if (poll_us > g_diag.poll_us_max[idx]) {
        g_diag.poll_us_max[idx] = poll_us;
    }
    bool probe = false;
    if (r == MP_NEW) {
        if (s_silent_on[idx]) {
            uint32_t dur = HAL_GetTick() - s_silence_start_ms[idx];
            if (dur > g_diag.silence_ms_max[idx]) {
                g_diag.silence_ms_max[idx] = dur;
            }
            diag_ev_t e = mk(EV_SILENCE_END, idx);
            e.a32 = dur;
            push(&e);
            s_silent_on[idx] = 0;
        }
        s_silent[idx] = 0;
    } else if (r == MP_EMPTY) {
        s_silent[idx]++;
        if (s_silent[idx] == DIAG_SILENCE_TICKS) {
            s_silent_on[idx] = 1;
            s_silence_start_ms[idx] = HAL_GetTick() - DIAG_SILENCE_TICKS * (TICK_US / 1000u);
            g_diag.silence_ep[idx]++;
            probe = true;
        }
    } else {                                     /* MP_FAIL: эпизод закрывается отказом, дальше смотрим REVIVE */
        s_silent[idx] = 0;
        s_silent_on[idx] = 0;
    }
    return probe;
}

void diag_silence_start(uint8_t idx, uint32_t regs, uint8_t regs_valid)
{
    diag_ev_t e = mk(EV_SILENCE, idx);
    e.d8 = regs_valid;
    e.a16 = sat16(s_silent[idx]);
    e.a32 = regs;
    push(&e);
}

void diag_tick_long(uint32_t total_us, const uint32_t poll_us[4], bool forced)
{
    g_diag.tick_long++;
    diag_ev_t e = mk(EV_TICK_LONG, 0);
    e.a8 = forced ? 1u : 0u;
    e.a16 = sat16(poll_us[0]);
    e.b16 = sat16(poll_us[1]);
    e.c16 = sat16(poll_us[2]);
    e.d16 = sat16(poll_us[3]);
    e.a32 = total_us;
    push(&e);
}

/* ------------------------------------------------------------------ печать (главный цикл) */
static const char *hal_name(uint8_t s)
{
    static const char *n[] = { "OK", "ERROR", "BUSY", "TIMEOUT" };
    return (s < 4u) ? n[s] : "?";
}

static const char *fault_name(uint8_t f)
{
    static const char *n[] = { "-", "NO_RESP", "BAD_WHO", "TYPE", "DMP_INIT", "PKT_LEN", "BUS", "DESYNC", "NO_EMD" };
    return (f < 9u) ? n[f] : "?";
}

static const char *stage_name(uint8_t s)
{
    static const char *n[] = { "-", "чтение FIFO_COUNT", "повтор FIFO_COUNT", "чтение FIFO", "сброс FIFO" };
    return (s < 5u) ? n[s] : "?";
}

static const char *step_name(uint8_t s)
{
    static const char *n[] = { "-", "INT_ENABLE=0", "FIFO_EN=0", "USER_CTRL=0", "USER_CTRL=RST",
                               "USER_CTRL=DMP+FIFO", "INT_ENABLE=DMP", "FIFO_EN=0" };
    return (s < 8u) ? n[s] : "?";
}

static const char *reason_name(uint8_t r)
{
    return (r == DR_OVERFLOW) ? "ПЕРЕПОЛНЕНИЕ" : (r == DR_DESYNC) ? "РАССИНХРОН" : (r == DR_BADQUAT) ? "КВАТЕРНИОН |q|≠1" : "ПОВТОР";
}

static const char *recover_name(uint8_t r)
{
    return (r == 0u) ? "лимит 3/с" : (r == 1u) ? "выполнено" : "НЕ удалось";
}

static void err_text(char *dst, size_t n, uint16_t e)
{
    dst[0] = 0;
    static const struct { uint16_t bit; const char *name; } t[] = {
        { 0x01, "BERR" }, { 0x02, "ARLO" }, { 0x04, "AF" }, { 0x08, "OVR" }, { 0x10, "DMA" }, { 0x20, "TIMEOUT" } };
    for (unsigned i = 0; i < sizeof t / sizeof t[0]; i++) {
        if (e & t[i].bit) {
            if (dst[0]) strncat(dst, "|", n - strlen(dst) - 1u);
            strncat(dst, t[i].name, n - strlen(dst) - 1u);
        }
    }
    if (!dst[0]) {
        strncpy(dst, "-", n - 1u);
        dst[n - 1u] = 0;
    }
}

static void print_regs(uint32_t regs, uint8_t valid)
{
    char b[4][5];
    for (int i = 0; i < 4; i++) {
        if (valid & (1u << i)) snprintf(b[i], sizeof b[i], "%02X", (unsigned)((regs >> (8 * i)) & 0xFFu));
        else snprintf(b[i], sizeof b[i], "??");
    }
    dbg_printf("      регистры MPU: USER_CTRL=0x%s PWR_MGMT_1=0x%s INT_ENABLE=0x%s FIFO_EN=0x%s\r\n", b[0], b[1], b[2], b[3]);
}

static void print_event(const diag_ev_t *e)
{
    unsigned long s = e->t_ms / 1000u, ms = e->t_ms % 1000u;
    switch (e->kind) {
    case EV_I2C_ERR: {
        char es[32];
        err_text(es, sizeof es, e->b16);
        dbg_printf("[%lu.%03lu] I2C%u ОШИБКА %s 0x%02X рег 0x%02X n=%u: HAL=%s err=%s, %lu мкс\r\n", s, ms, e->who,
                   (e->c8 & 1u) ? "запись" : "чтение", e->a8, e->a16 & 0xFFu, (unsigned)(e->a16 >> 8),
                   hal_name(e->b8), es, (unsigned long)e->a32);
        dbg_printf("      SR1=0x%04X SR2=0x%04X I2C_state=0x%02X SDA=%u SCL=%u, восстановление шины: %s\r\n", e->c16,
                   e->d16, e->d8, (e->c8 >> 1) & 1u, (e->c8 >> 2) & 1u, recover_name((e->c8 >> 3) & 3u));
        break;
    }
    case EV_I2C_BUSY:
        dbg_printf("[%lu.%03lu] I2C%u BUSY до обмена >300 мкс: SDA=%u SCL=%u, восстановление: %s, BUSY после: %u\r\n",
                   s, ms, e->who, e->a8, e->b8, recover_name(e->c8), e->d8);
        break;
    case EV_MPU_FAIL: {
        char cnt[8];
        if (e->a16 == 0xFFFFu) snprintf(cnt, sizeof cnt, "?"); else snprintf(cnt, sizeof cnt, "%u", e->a16);
        dbg_printf("[%lu.%03lu] MPU%u (I2C%u 0x%02X) ОТКАЗ: %s, этап: %s%s%s\r\n", s, ms, e->who, e->b16 & 0xFFu,
                   e->b16 >> 8, fault_name(e->a8), stage_name(e->b8), e->c8 ? ", шаг " : "", e->c8 ? step_name(e->c8) : "");
        dbg_printf("      FIFO_COUNT=%s, ошибок шины у датчика всего=%lu, живы MPU0..3: %u%u%u%u\r\n", cnt,
                   (unsigned long)e->a32, e->d8 & 1u, (e->d8 >> 1) & 1u, (e->d8 >> 2) & 1u, (e->d8 >> 3) & 1u);
        break;
    }
    case EV_MPU_REVIVE:
        dbg_printf("[%lu.%03lu] MPU%u оживление: %s, WHO=0x%02X, простой %u мс, попытка %u%s%s\r\n", s, ms, e->who,
                   (e->a8 == DV_OK) ? "УСПЕХ" : (e->a8 == DV_NO_WHO) ? "WHO не прочитан" :
                   (e->a8 == DV_BAD_WHO) ? "WHO не совпал" : "сброс FIFO не прошёл",
                   e->b8, e->b16, e->a16, e->c8 ? ", шаг " : "", e->c8 ? step_name(e->c8) : "");
        if (e->d8) {
            print_regs(e->a32, e->d8);
        }
        break;
    case EV_FIFO_RESET:
        dbg_printf("[%lu.%03lu] MPU%u сброс FIFO: %s, count=%u/%u, %lu.%lu мс, %s%s%s, сбросов всего=%lu\r\n", s, ms, e->who,
                   reason_name(e->a8), e->a16, e->b16, (unsigned long)(e->c16 / 1000u), (unsigned long)((e->c16 % 1000u) / 100u),
                   e->b8 ? "успешно" : "НЕ удался", (!e->b8 && e->c8) ? ", шаг " : "",
                   (!e->b8 && e->c8) ? step_name(e->c8) : "", (unsigned long)e->a32);
        break;
    case EV_SILENCE:
        dbg_printf("[%lu.%03lu] MPU%u ТИШИНА: %u тиков подряд нет новых пакетов (датчик не помечен отказавшим)\r\n", s, ms,
                   e->who, e->a16);
        if (e->d8) {
            print_regs(e->a32, e->d8);
        }
        break;
    case EV_SILENCE_END:
        dbg_printf("[%lu.%03lu] MPU%u пакеты возобновились после %lu мс тишины\r\n", s, ms, e->who, (unsigned long)e->a32);
        break;
    case EV_TICK_LONG:
        dbg_printf("[%lu.%03lu] ЦИКЛ ОПРОСА ДОЛГИЙ: %lu.%03lu мс (период %u мс)%s. MPU0..3, мкс: %u %u %u %u\r\n", s, ms,
                   (unsigned long)(e->a32 / 1000u), (unsigned long)(e->a32 % 1000u), (unsigned)(TICK_US / 1000u),
                   e->a8 ? ", прерван" : "", e->a16, e->b16, e->c16, e->d16);
        break;
    default:
        break;
    }
}

void diag_flush(uint32_t max_lines)
{
    uint32_t n = 0;
    while (s_tail != s_head) {
        if (!dbg_is_blocking() && dbg_tx_free() < 320u) {
            break;                                       /* идёт запись: не ждать UART, допечатаем позже */
        }
        diag_ev_t e = s_ring[s_tail % DIAG_RING_N];
        __DMB();
        s_tail = s_tail + 1u;
        print_event(&e);
        if (max_lines != 0u && ++n >= max_lines) {
            break;
        }
    }
    if (g_diag.log_dropped != s_reported_dropped && (dbg_is_blocking() || dbg_tx_free() >= 80u)) {
        dbg_printf("[журнал] не поместилось событий: %lu (всего)\r\n", (unsigned long)g_diag.log_dropped);
        s_reported_dropped = g_diag.log_dropped;
    }
}

/* Стек растёт вниз от _estack; всё между _end (конец .bss) и _estack — резерв кучи и стека (линкер: ._user_heap_stack).
 * Закрашиваем этот промежуток, потом смотрим, докуда краска уцелела: это и есть запас RAM, проверенный в работе. */
extern uint32_t _end;
extern uint32_t _estack;
#define STACK_PAINT 0xA5A5A5A5u

void diag_stack_paint(void)
{
    uint32_t *p = &_end;
    uint32_t *sp = (uint32_t *)(uintptr_t)__get_MSP();
    while (p + 16 < sp) {                                 /* 64 байта под кадры самой функции оставляем нетронутыми */
        *p++ = STACK_PAINT;
    }
}

uint32_t diag_stack_untouched(uint32_t *total)
{
    uint32_t *p = &_end;
    uint32_t n = 0;
    while (p < &_estack && *p == STACK_PAINT) {
        p++;
        n += 4u;
    }
    if (total) {
        *total = (uint32_t)((uint8_t *)&_estack - (uint8_t *)&_end);
    }
    return n;
}

void diag_print_stats(void)
{
    for (int i = 0; i < 4; i++) {
        dbg_printf(" ДИАГ MPU%d: отказов=%lu оживлений=%lu неудач=%lu | сбросы FIFO: перепол.=%lu рассинхр.=%lu повтор=%lu\r\n", i,
                   (unsigned long)g_diag.deaths[i], (unsigned long)g_diag.revives[i], (unsigned long)g_diag.revive_fail[i],
                   (unsigned long)g_diag.reset_ovf[i], (unsigned long)g_diag.reset_desync[i],
                   (unsigned long)g_diag.reset_badq[i]);
        dbg_printf("       тишина: эпизодов=%lu, макс %lu мс | простой: всего %lu мс, макс %lu мс\r\n",
                   (unsigned long)g_diag.silence_ep[i], (unsigned long)g_diag.silence_ms_max[i],
                   (unsigned long)g_diag.dead_ms_total[i], (unsigned long)g_diag.dead_ms_max[i]);
        dbg_printf("       опрос макс %lu мкс | последний отказ: %s / %s\r\n", (unsigned long)g_diag.poll_us_max[i],
                   fault_name(g_diag.last_fault[i]), stage_name(g_diag.last_stage[i]));
    }
    dbg_printf(" ДИАГ: долгих циклов опроса (>%u мс)=%lu, потеряно записей журнала=%lu\r\n", (unsigned)(TICK_US / 1000u),
               (unsigned long)g_diag.tick_long, (unsigned long)g_diag.log_dropped);
    uint32_t tot;
    uint32_t free_b = diag_stack_untouched(&tot);
    dbg_printf(" Стек+куча: всего %lu Б, нетронуто %lu Б, занято %lu Б\r\n", (unsigned long)tot,
               (unsigned long)free_b, (unsigned long)(tot - free_b));
}
