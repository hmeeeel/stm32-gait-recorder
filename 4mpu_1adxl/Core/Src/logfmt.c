#include "logfmt.h"
#include "crc16.h"
#include <string.h>

static uint8_t *p8(uint8_t *p, uint8_t v)   { *p++ = v; return p; }
static uint8_t *p16(uint8_t *p, uint16_t v) { *p++ = (uint8_t)v; *p++ = (uint8_t)(v >> 8); return p; }
static uint8_t *p32(uint8_t *p, uint32_t v)
{
    *p++ = (uint8_t)v;
    *p++ = (uint8_t)(v >> 8);
    *p++ = (uint8_t)(v >> 16);
    *p++ = (uint8_t)(v >> 24);
    return p;
}

/* Смещения заголовка v3 — те же, что в tools/FORMAT.md и tools/gait_check.py */
#define H_MPU_DESC      32u     /* 4 × 32 */
#define H_ADXL_DESC     160u    /* 32 */
#define H_FRAME_TABLE   192u    /* счётчик + 3 резерв + N × 8 */

/* Строка таблицы типов кадров: sync0, sync1, полная длина (без элементов), смещение счётчика (0xFF — длина
 * постоянная), длина элемента, вид кадра. По ней анализатор пропускает незнакомые кадры. */
static uint8_t *frame_type(uint8_t *p, uint8_t s0, uint8_t s1, uint16_t base, uint8_t cnt_off, uint8_t item, uint8_t kind)
{
    p = p8(p, s0);
    p = p8(p, s1);
    p = p16(p, base);
    p = p8(p, cnt_off);
    p = p8(p, item);
    p = p8(p, kind);
    p = p8(p, 0);
    return p;
}

size_t lf_put_header(uint8_t out[LF_HEADER_BYTES], const lf_header_t *h)
{
    memset(out, 0, LF_HEADER_BYTES);
    uint8_t *p = out;

    *p++ = 'G'; *p++ = 'A'; *p++ = 'I'; *p++ = 'T';           /* 0  сигнатура */
    p = p8(p, LF_FORMAT_VERSION);                              /* 4  */
    p = p8(p, h->n_mpu);                                       /* 5  */
    p = p16(p, LF_HEADER_BYTES);                               /* 6  */
    p = p32(p, h->fw_version);                                 /* 8  */
    p = p8(p, h->mode);                                        /* 12 */
    p = p8(p, h->clk_src);                                     /* 13 */
    p = p16(p, 0);                                             /* 14 */
    p = p32(p, h->sysclk_hz);                                  /* 16 */
    p = p32(p, h->tick_us);                                    /* 20 */
    p = p32(p, h->start_fattime);                              /* 24 */
    /* 28…31 резерв */

    for (int i = 0; i < 4; i++) {                              /* 32 + 32·i */
        const mpu_desc_t *m = &h->mpu[i];
        p = out + H_MPU_DESC + 32u * (uint32_t)i;
        p = p8(p, m->bus);
        p = p8(p, m->addr);
        p = p8(p, m->seg);
        p = p8(p, m->type);
        p = p8(p, m->who);
        p = p8(p, m->mode);
        p = p8(p, m->state);
        p = p8(p, 0);
        p = p16(p, m->rate_hz);
        p = p16(p, m->accel_fsr_g);
        p = p16(p, m->gyro_fsr_dps);
        p = p16(p, m->lpf_hz);
        for (int j = 0; j < 9; j++) {
            p = p8(p, (uint8_t)h->mount[i][j]);
        }
    }

    p = out + H_ADXL_DESC;                                     /* 160 */
    p = p8(p, h->adxl_present);
    p = p8(p, h->adxl_devid);
    p = p8(p, h->adxl_bw_rate);
    p = p8(p, h->adxl_data_format);
    p = p8(p, h->adxl_fifo_ctl);
    p = p8(p, h->adxl_int_enable);
    p = p8(p, (uint8_t)(h->adxl_fifo_ctl & 0x1Fu));            /* watermark */
    p = p8(p, 0);
    p = p16(p, h->adxl_odr_hz);
    p = p16(p, h->adxl_range_g);
    p = p16(p, h->adxl_lsb_per_g);
    p = p16(p, 0);
    for (int j = 0; j < 9; j++) {
        p = p8(p, (uint8_t)h->adxl_mount[j]);
    }

    p = out + H_FRAME_TABLE;                                   /* 192 */
    p = p8(p, 3);
    p += 3;
    p = frame_type(p, 0xAA, LF_SYNC_M, LF_FRAME_M_BYTES, 0xFF, 0, LF_KIND_M);
    p = frame_type(p, 0xAA, LF_SYNC_A, LF_FRAME_A_BASE, 8, 6, LF_KIND_A);
    p = frame_type(p, 'E', 'N', LF_END_BYTES, 0xFF, 0, LF_KIND_END);
    /* … 509 — резерв (нули) */

    uint16_t crc = crc16_ccitt(out, LF_HEADER_BYTES - 2u);
    out[LF_HEADER_BYTES - 2] = (uint8_t)crc;
    out[LF_HEADER_BYTES - 1] = (uint8_t)(crc >> 8);
    return LF_HEADER_BYTES;
}

size_t lf_put_frame_m(uint8_t out[LF_FRAME_M_BYTES], const lf_frame_m_t *f)
{
    uint8_t *p = out;
    *p++ = 0xAA; *p++ = LF_SYNC_M;
    p = p16(p, f->tick);
    p = p8(p, f->state);
    p = p8(p, f->event);
    p = p8(p, f->valid);
    p = p32(p, f->time_us);
    for (int i = 0; i < 4; i++) {                              /* 11 + 30·i */
        for (int j = 0; j < 4; j++) {
            p = p32(p, (uint32_t)f->s[i].q[j]);
        }
        for (int j = 0; j < 3; j++) {
            p = p16(p, (uint16_t)f->s[i].a[j]);
        }
        for (int j = 0; j < 3; j++) {
            p = p16(p, (uint16_t)f->s[i].g[j]);
        }
        p = p8(p, f->npk[i]);
        p = p8(p, f->st[i]);
    }
    uint16_t crc = crc16_ccitt(out, (size_t)(p - out));       /* байты 0–130 */
    p = p16(p, crc);
    return (size_t)(p - out);
}

size_t lf_frame_a_len(uint8_t n)
{
    return LF_FRAME_A_BASE + 6u * (size_t)n;
}

size_t lf_put_frame_a(uint8_t *out, const lf_frame_a_t *f)
{
    uint8_t *p = out;
    *p++ = 0xAA; *p++ = LF_SYNC_A;
    p = p16(p, f->seq);
    p = p32(p, f->t_irq);
    p = p8(p, f->n);
    p = p8(p, f->flags);
    if (f->n) {
        memcpy(p, f->samples, 6u * f->n);
        p += 6u * f->n;
    }
    uint16_t crc = crc16_ccitt(out, (size_t)(p - out));
    p = p16(p, crc);
    return (size_t)(p - out);
}

static uint16_t sat16(uint32_t v) { return (v > 0xFFFFu) ? 0xFFFFu : (uint16_t)v; }

size_t lf_put_end(uint8_t out[LF_END_BYTES], const lf_end_t *e)
{
    memset(out, 0, LF_END_BYTES);
    uint8_t *p = out;
    *p++ = 'E'; *p++ = 'N'; *p++ = 'D'; *p++ = 'F';
    p = p8(p, e->reason);                                      /* 4 */
    p = p8(p, LF_FORMAT_VERSION);                              /* 5 (в v2 — 0) */
    p = p32(p, e->m_written);                                  /* 6 */
    p = p32(p, e->a_written);
    p = p32(p, e->m_dropped);
    p = p32(p, e->a_dropped);
    for (int i = 0; i < 4; i++) p = p32(p, e->fifo_resets[i]);   /* 22 */
    for (int i = 0; i < 4; i++) p = p32(p, e->empty_ticks[i]);   /* 38 */
    for (int i = 0; i < 4; i++) p = p32(p, e->dropped_pkts[i]);  /* 54 */
    for (int i = 0; i < 4; i++) p = p16(p, e->bus_err[i]);       /* 70 */
    for (int i = 0; i < 4; i++) p = p8(p, e->mpu_fail[i]);       /* 78 */
    p = p32(p, e->adxl_overrun);                               /* 82 */
    p = p16(p, e->spi_err);                                    /* 86 */
    p = p8(p, e->adxl_fail);                                   /* 88 */
    p = p8(p, 0);                                              /* 89 */
    p = p32(p, e->ticks_missed);                               /* 90 */
    p = p32(p, e->tick_slips);                                 /* 94 */
    p = p32(p, e->cycle_overruns);                             /* 98 */
    p = p32(p, e->adxl_samples);                               /* 102 */
    p = p32(p, e->adxl_wdt_kicks);                             /* 106 */
    p = p16(p, e->sd_write_max_ms);                            /* 110 */
    p = p16(p, e->qm_peak);                                    /* 112 */
    p = p16(p, e->qa_peak);                                    /* 114 */
    p = p32(p, e->t_start_us);                                 /* 116 */
    p = p32(p, e->t_stop_us);                                  /* 120 */
    p = p16(p, sat16(e->uart_dropped));                        /* 124 */
    uint16_t crc = crc16_ccitt(out, LF_END_BYTES - 2u);        /* байты 0–125 */
    out[LF_END_BYTES - 2] = (uint8_t)crc;
    out[LF_END_BYTES - 1] = (uint8_t)(crc >> 8);
    return LF_END_BYTES;
}
