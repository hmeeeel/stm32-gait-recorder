/**
 * adxl345.h — ADXL345 (модуль HW-860) на SPI1, 3200 Гц, FIFO stream + watermark 16 (раздел 7 ТЗ).
 * Основание параметров — ADXL345 Data Sheet Rev. G (ссылки на разделы — в adxl345.c и в приложении к ТЗ).
 * ТРЕБОВАНИЕ: EXTI1 (PB1) в CubeMX не включать — модуль настраивает вывод и прерывание сам.
 */
#ifndef ADXL345_H
#define ADXL345_H

#include <stdint.h>
#include <stdbool.h>
#include "spsc.h"

typedef struct {
    bool     present;
    uint8_t  fault;                 /* 0 — нет; 1 — DEVID не 0xE5; 2 — регистры не совпали при чтении назад; 3 — SPI */
    uint8_t  devid, bw_rate, data_format, fifo_ctl, int_enable;   /* значения, прочитанные из датчика */
    uint32_t spi_hz;                /* фактическая скорость SPI1 */
    volatile uint32_t irq_count;
    volatile uint32_t samples;      /* всего отсчётов с начала работы */
    volatile uint32_t overrun;      /* событий overrun (бит INT_SOURCE D0) */
    volatile uint32_t spi_err;      /* ошибки обмена и недопустимое n */
    volatile uint32_t empty_irq;    /* прерывание при n = 0 */
    volatile uint32_t isr_us_max;   /* длительность обработчика, мкс */
    volatile uint16_t seq;          /* номер кадра A */
    volatile uint32_t last_isr_us;  /* время последнего обработчика (now_us) — для сторожа */
    volatile uint32_t wdt_kicks;    /* сколько раз сторож вызвал обработчик программно (потерянный фронт INT1) */
    volatile bool     running;      /* прерывание включено, поток идёт */
} adxl_t;

extern adxl_t g_adxl;

/* Куда ISR кладёт результат */
typedef struct {
    spsc_t *qa;                          /* очередь кадров A */
    volatile uint8_t *rec_active;        /* 1 — кадры пишутся в очередь */
} adxl_sink_t;

bool adxl_init(void);                    /* true — датчик исправен, прерывание включено */
void adxl_bind(const adxl_sink_t *s);
void adxl_stop(void);                    /* отключить прерывание (перед повторной инициализацией) */
void adxl_reset_counters(void);          /* счётчики сеанса: overrun, spi_err, seq */
void adxl_isr(void);
/* Сторож потока: вызывать периодически (обработчик тика, раз в 5 мс). Если INT1 высокий, а обработчика не было
 * дольше ADXL_WDT_US, — фронт потерян (прерывание по фронту больше не придёт), обработчик вызывается программно. */
void adxl_watchdog(uint32_t now);

#endif
