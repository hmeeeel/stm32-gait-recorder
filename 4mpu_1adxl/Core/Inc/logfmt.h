/**
 * logfmt.h — сериализация формата файла, версия 3 (описание — tools/FORMAT.md). Little-endian, явная запись байтов
 * (без упакованных структур: результат не зависит от выравнивания и компилятора).
 *
 * Расширяемость: заголовок содержит таблицу типов кадров (синхрослово, длина, где лежит счётчик элементов).
 * Анализатор по ней умеет пропускать кадры незнакомых ему типов; новые поля добавляются в резерв заголовка,
 * новые типы кадров — новой строкой таблицы. Номер версии меняется только при несовместимых изменениях.
 */
#ifndef LOGFMT_H
#define LOGFMT_H

#include <stdint.h>
#include <stddef.h>
#include "app_config.h"

#define LF_STATE_RECORD  3u
#define LF_STATE_ERROR   5u
#define LF_MODE_BOTH     0u   /* заголовок: в файле кадры M и A (запись по B1) */
#define LF_MODE_MPU      1u   /* только кадры M (тест m) */
#define LF_MODE_ADXL     2u   /* только кадры A (тест a) */
#define LF_EV_NONE       0u
#define LF_EV_START      1u
#define LF_EV_STOP       2u
#define LF_FLAG_OVERRUN  0x01u
#define LF_FLAG_SPIERR   0x02u
#define LF_FLAG_EMPTY    0x04u

#define LF_MPU_MODE_DMP6Q 0u  /* режим MPU: DMP, 6-осевой кватернион + сырой акселерометр + калиброванный гироскоп */
/* резерв на будущее: 1 — сырые данные из FIFO (акселерометр + гироскоп) с частотой rate_hz */

#define LF_SYNC_M        0x57u  /* AA 57 — кадр M v3 (в v2 было AA 55, 125 байт) */
#define LF_SYNC_A        0x56u  /* AA 56 — кадр A (не менялся) */
#define LF_KIND_M        1u
#define LF_KIND_A        2u
#define LF_KIND_END      3u

typedef struct {
    int32_t q[4];      /* Q30, порядок w, x, y, z */
    int16_t a[3];      /* сырой акселерометр, LSB; масштаб — accel_fsr_g из заголовка (32768 / fsr LSB/g) */
    int16_t g[3];      /* гироскоп DMP, LSB; масштаб — gyro_fsr_dps из заголовка (32768 / fsr LSB/(°/с)) */
} mpu_sample_t;

typedef struct {
    uint8_t  bus, addr, seg, type, who, mode, state;
    uint16_t rate_hz, accel_fsr_g, gyro_fsr_dps, lpf_hz;
} mpu_desc_t;

typedef struct {
    uint8_t    n_mpu;
    uint8_t    mode;            /* LF_MODE_* */
    uint8_t    clk_src;         /* CLK_SRC_* из clock.h */
    uint32_t   fw_version;
    uint32_t   sysclk_hz;
    uint32_t   tick_us;
    uint32_t   start_fattime;   /* дата и время начала (формат FAT), 0 — часы не установлены */
    mpu_desc_t mpu[4];
    int8_t     mount[4][9];
    uint8_t    adxl_present, adxl_devid, adxl_bw_rate, adxl_data_format, adxl_fifo_ctl, adxl_int_enable;
    uint16_t   adxl_odr_hz, adxl_range_g, adxl_lsb_per_g;
    int8_t     adxl_mount[9];
} lf_header_t;

typedef struct {
    uint16_t tick;
    uint8_t  state;
    uint8_t  event;
    uint8_t  valid;        /* бит i = датчик i дал свежий достоверный пакет на этом тике */
    uint32_t time_us;
    mpu_sample_t s[4];
    uint8_t  npk[4];       /* младшие 4 бита — пакетов прочитано из FIFO за тик, старшие — осталось в FIFO */
    uint8_t  st[4];        /* биты 0–1: состояние датчика (0 нет, 1 исправен, 2 отказ); биты 4–7: код отказа MF_* */
} lf_frame_m_t;

typedef struct {
    uint16_t seq;
    uint32_t t_irq;
    uint8_t  n;
    uint8_t  flags;
    const uint8_t *samples;   /* 6·n байт в порядке чтения: X0 X1 Y0 Y1 Z0 Z1 */
} lf_frame_a_t;

typedef struct {
    uint8_t  reason;           /* 0 кнопка/конец теста, 1 ошибка карты, 2 карта заполнена, 3 низкий заряд */
    uint32_t m_written, a_written, m_dropped, a_dropped;
    uint32_t fifo_resets[4], empty_ticks[4], dropped_pkts[4];
    uint16_t bus_err[4];
    uint8_t  mpu_fail[4];
    uint32_t adxl_overrun;
    uint16_t spi_err;
    uint8_t  adxl_fail;
    /* v3 */
    uint32_t ticks_missed, tick_slips, cycle_overruns, adxl_samples, adxl_wdt_kicks;
    uint16_t sd_write_max_ms, qm_peak, qa_peak;
    uint32_t t_start_us, t_stop_us;
    uint32_t uart_dropped;
} lf_end_t;

size_t lf_put_header(uint8_t out[LF_HEADER_BYTES], const lf_header_t *h);
size_t lf_put_frame_m(uint8_t out[LF_FRAME_M_BYTES], const lf_frame_m_t *f);
size_t lf_put_frame_a(uint8_t *out, const lf_frame_a_t *f);          /* LF_FRAME_A_BASE + 6·n байт */
size_t lf_put_end(uint8_t out[LF_END_BYTES], const lf_end_t *e);
size_t lf_frame_a_len(uint8_t n);

#endif
