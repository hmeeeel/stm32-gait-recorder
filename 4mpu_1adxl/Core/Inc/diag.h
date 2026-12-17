/**
 * diag.h — журнал событий «смерти» MPU и ошибок I2C. Только наблюдение: логику опроса не меняет.
 * События кладутся в кольцо из обработчика тика (ISR) и из инициализации; печатает их ТОЛЬКО главный цикл
 * (diag_flush), поэтому UART из прерываний не используется. Выключается одной строкой: DIAG_MPU_LOG 0.
 */
#ifndef DIAG_H
#define DIAG_H

#include <stdint.h>
#include <stdbool.h>
#include "i2c_bus.h"
#include "mpu_drv.h"

/* Этап, на котором датчик получил отказ */
enum { DS_COUNT = 1, DS_COUNT_RECHECK, DS_FIFO_READ, DS_RESET };
/* Причина сброса FIFO */
enum { DR_OVERFLOW = 1, DR_DESYNC, DR_RECHECK, DR_BADQUAT };
/* Результат попытки оживить датчик */
enum { DV_OK = 0, DV_NO_WHO, DV_BAD_WHO, DV_RESET_FAIL };

typedef struct {
    uint16_t sr1, sr2, err;      /* регистры I2C и HAL_I2C_GetError() сразу после сбоя (до восстановления шины) */
    uint8_t  state;              /* HAL_I2C_GetState() */
    uint8_t  sda, scl;           /* уровни линий до восстановления: 1 — высокий */
} diag_i2c_snap_t;

/* Счётчики с начала сеанса (сбрасываются при инициализации и при старте записи) */
typedef struct {
    uint32_t deaths[4], revives[4], revive_fail[4];
    uint32_t reset_ovf[4], reset_desync[4], reset_recheck[4], reset_badq[4];
    uint32_t silence_ep[4], silence_ms_max[4];
    uint32_t dead_ms_total[4], dead_ms_max[4];
    uint32_t poll_us_max[4];
    uint32_t tick_long;
    uint32_t log_dropped;        /* событий не поместилось в кольцо */
    uint8_t  last_fault[4], last_stage[4];
} diag_stats_t;

extern diag_stats_t g_diag;

void diag_reset_stats(void);                                       /* вызывать, когда прерывания не пишут статистику */
void diag_i2c_snap(const i2c_bus_t *b, diag_i2c_snap_t *s);
void diag_i2c_error(uint8_t bus, uint8_t addr7, uint8_t reg, uint16_t n, bool wr, uint8_t hal_st,
                    const diag_i2c_snap_t *s, uint32_t dur_us, uint8_t recover);   /* recover: 0 лимит, 1 ок, 2 не удалось */
void diag_i2c_busy(uint8_t bus, const diag_i2c_snap_t *s, uint8_t recover, bool still_busy);
void diag_mpu_fail(uint8_t idx, uint8_t fault, uint8_t stage, uint8_t step, uint16_t count);
void diag_mpu_revive(uint8_t idx, uint8_t result, uint8_t who, uint8_t step, uint32_t regs, uint8_t regs_valid);
void diag_fifo_reset(uint8_t idx, uint8_t reason, bool ok, uint8_t step, uint16_t count, uint16_t cap,
                     uint32_t dur_us, uint32_t total_resets);
bool diag_poll(uint8_t idx, mpu_poll_t r, uint32_t poll_us);       /* true — пора снять регистры датчика (начало «тишины») */
void diag_silence_start(uint8_t idx, uint32_t regs, uint8_t regs_valid);
void diag_tick_long(uint32_t total_us, const uint32_t poll_us[4], bool forced);

void diag_stack_paint(void);             /* закрасить свободную RAM между концом .bss и стеком (вызвать первым делом в app_init) */
uint32_t diag_stack_untouched(uint32_t *total);   /* сколько байт от конца .bss до дна стека ни разу не было затронуто */
void diag_flush(uint32_t max_lines);     /* главный цикл: напечатать накопленные события (0 — все); во время записи
                                          * печатает, только пока в кольце UART есть место (не тормозит запись) */
void diag_print_stats(void);             /* сводка по датчикам */

#endif
