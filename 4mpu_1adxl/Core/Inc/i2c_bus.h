/**
 * i2c_bus.h — обмен по I2C1/I2C2 (ФТ-1.7).
 *
 * Два способа обмена:
 *  1) блокирующий (i2cb_read / i2cb_write) — инициализация MotionDriver, сброс FIFO, диагностика. Таймаут HAL считается
 *     на всю транзакцию в мс SysTick: заданные 2 мс дают 2–3 мс. Флаг BUSY проверяется ДО обращения (HAL ждал бы 25 мс).
 *  2) асинхронный через DMA (i2cb_read_start + i2cb_async_result) — рабочий опрос FIFO MPU на каждом тике.
 *     Байты принимает DMA, NACK/STOP формирует аппаратура (бит LAST): участков, критичных по времени, у процессора нет,
 *     прерывания не маскируются, обе шины работают одновременно, процессор свободен.
 *
 * Каналы DMA1 (RM0008, табл. 78): I2C1_RX — канал 7, I2C1_TX — 6, I2C2_RX — 5, I2C2_TX — 4.
 * Каналы 4/5 общие с SPI2 (SD), 6/7 — с USART2: поэтому SD и UART работают без DMA.
 * ТРЕБОВАНИЕ: в CubeMX НЕ включать DMA для I2C и прерывания I2C1/I2C2 (EV/ER) — модуль настраивает их сам,
 * обработчики DMA1_Channel4..7_IRQHandler и I2Cx_EV/ER_IRQHandler определены в i2c_bus.c.
 */
#ifndef I2C_BUS_H
#define I2C_BUS_H

#include <stdint.h>
#include <stdbool.h>
#include "hw.h"

enum { I2CA_IDLE = 0, I2CA_BUSY, I2CA_DONE, I2CA_ERR };     /* состояние асинхронного обмена */
typedef enum { A_BUSY = 0, A_OK, A_FAIL } i2c_ares_t;

typedef struct {
    I2C_HandleTypeDef *h;
    GPIO_TypeDef *port;
    uint16_t scl_pin, sda_pin;
    uint8_t  id;                    /* 1 или 2 */
    uint32_t timeout_ms;
    uint32_t rec_window_start;      /* начало текущей секунды для лимита восстановлений */
    uint8_t  rec_in_window;
    uint32_t recoveries;
    uint32_t errors;
    uint32_t err_cnt[7];            /* по типам: BERR, ARLO, AF, OVR, TIMEOUT, BUSY до обмена, таймаут DMA */
    /* асинхронный обмен */
    DMA_HandleTypeDef *dma_rx, *dma_tx;
    IRQn_Type irq_ev, irq_er, irq_dma_rx;
    volatile uint8_t async;         /* I2CA_* */
    uint8_t  a_addr, a_reg;
    uint16_t a_n;
    uint32_t a_t0;                  /* DWT->CYCCNT в момент запуска */
    uint32_t a_limit;               /* таймаут в тактах ядра */
    volatile uint16_t cb_sr1, cb_sr2, cb_err;   /* снимок в обработчике ошибки */
    uint32_t dma_ok, dma_us_max;    /* статистика: успешных обменов, самый долгий, мкс */
    uint32_t berr_ignored;          /* ложных BERR, сброшенных без прерывания обмена (errata F103) */
} i2c_bus_t;

void i2cb_init_buses(void);                           /* связывает i2c_bus_t с hi2c1/hi2c2, настраивает DMA и NVIC */
i2c_bus_t *i2cb_get(uint8_t bus_id);                  /* 1 или 2 */
bool i2cb_read(i2c_bus_t *b, uint8_t addr7, uint8_t reg, uint8_t *dst, uint16_t n);
bool i2cb_write(i2c_bus_t *b, uint8_t addr7, uint8_t reg, const uint8_t *src, uint16_t n);
bool i2cb_recover(i2c_bus_t *b, bool force);          /* до 9 импульсов SCL, STOP, повторная инициализация */

/* Асинхронное чтение (n ≥ 2). false — обмен не запущен (ошибка уже учтена и записана в журнал).
 * По завершении вызывается hook (из прерывания с приоритетом 0): он должен только разбудить обработчик. */
void i2cb_set_async_hook(void (*hook)(void));
bool i2cb_read_start(i2c_bus_t *b, uint8_t addr7, uint8_t reg, uint8_t *dst, uint16_t n);
/* Итог асинхронного обмена: A_BUSY — ещё идёт; A_OK / A_FAIL — завершён, шина свободна (при A_FAIL ошибка учтена,
 * шина восстановлена). Если обмен идёт дольше таймаута — прерывается здесь же (A_FAIL). */
i2c_ares_t i2cb_async_result(i2c_bus_t *b);
void i2cb_async_abort(i2c_bus_t *b);                  /* принудительно прервать (обмен не уложился в период тика) */

#endif
