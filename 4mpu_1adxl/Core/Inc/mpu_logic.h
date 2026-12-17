/**
 * mpu_logic.h — чистая логика опроса FIFO MPU и разбора пакета DMP (без HAL, тестируется на ПК).
 */
#ifndef MPU_LOGIC_H
#define MPU_LOGIC_H

#include <stdint.h>
#include <stdbool.h>
#include "logfmt.h"

typedef enum {
    FP_EMPTY = 0,        /* пакетов нет: пустой тик (valid = 0, счётчик пустых тиков) */
    FP_READ,             /* есть n_pkts полных пакетов */
    FP_RECHECK,          /* остаток, не кратный 28: перечитать FIFO_COUNT один раз (уточнение к ФТ-1.6) */
    FP_RESET_DESYNC,     /* остаток не кратный 28 подтверждён: сброс FIFO (ФТ-1.6) */
    FP_RESET_OVERFLOW    /* FIFO заполнен до предела: сброс (ФТ-1.6) */
} fifo_action_t;

typedef struct {
    fifo_action_t act;
    uint16_t n_pkts;
} fifo_plan_t;

/* count — значение FIFO_COUNT; cap — ёмкость FIFO в байтах; rechecked — это уже повторное чтение */
fifo_plan_t mpu_fifo_plan(uint16_t count, uint16_t cap, bool rechecked);

/* Разбор 28-байтового пакета DMP: кватернион 4×int32, акселерометр 3×int16, гироскоп 3×int16, все big-endian */
void mpu_parse_packet(const uint8_t p[MPU_PACKET_LEN], mpu_sample_t *out);

/* Проверка осмысленности кватерниона: |q|² в пределах ±25 % от 1.0 (Q30). 0 — все нули (DMP ещё не выдал) */
bool mpu_quat_plausible(const mpu_sample_t *s);

#endif
