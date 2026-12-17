/**
 * spsc.h — кольцевая очередь байт «один писатель — один читатель» (ФТ-2.8).
 * Писатель — прерывание (кадр кладётся целиком или не кладётся), читатель — главный цикл.
 * Полезная ёмкость size-1 (один байт отдан под различение «пусто/полно»).
 */
#ifndef SPSC_H
#define SPSC_H
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint8_t *buf;
    uint32_t size;
    volatile uint32_t head;      /* пишет только писатель */
    volatile uint32_t tail;      /* пишет только читатель */
    volatile uint32_t dropped;   /* кадров отброшено из-за переполнения */
    volatile uint32_t put_ok;    /* кадров принято */
    volatile uint32_t peak;      /* наибольшее заполнение, байт (для диагностики запаса) */
} spsc_t;

void     spsc_init(spsc_t *q, uint8_t *storage, uint32_t size);
void     spsc_reset(spsc_t *q);                                  /* только при остановленном писателе */
bool     spsc_put(spsc_t *q, const uint8_t *frame, uint32_t len); /* писатель */
uint32_t spsc_used(const spsc_t *q);                              /* читатель */
uint32_t spsc_peek(const spsc_t *q, uint32_t offset, uint8_t *dst, uint32_t n); /* читатель, без изъятия */
void     spsc_consume(spsc_t *q, uint32_t n);                      /* читатель */
uint32_t spsc_linear(const spsc_t *q, const uint8_t **p);         /* читатель: непрерывный кусок от tail (без копирования) */
/* Записать блок прямо в память очереди (только при остановленном писателе, например заголовок файла в начале записи) */
uint8_t *spsc_claim(spsc_t *q, uint32_t len);                      /* NULL — нет непрерывного места */
void     spsc_commit(spsc_t *q, uint32_t len);
#endif
