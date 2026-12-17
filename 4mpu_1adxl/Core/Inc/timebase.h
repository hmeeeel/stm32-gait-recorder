/**
 * timebase.h — TIM2: 1 МГц, 16 бит, свободный счёт, программное расширение до 32 бит (ФТ-1.2).
 * Канал CC1 задаёт тик каждые TICK_US мкс. Все метки времени — now_us().
 * ТРЕБОВАНИЕ: TIM2 в CubeMX не включать (NVIC TIM2 тоже) — модуль настраивает его сам.
 */
#ifndef TIMEBASE_H
#define TIMEBASE_H

#include <stdint.h>
#include <stdbool.h>

bool     tb_init(void);                 /* false, если тактовая частота таймера не кратна 1 МГц */
uint32_t now_us(void);                  /* можно вызывать из любого прерывания */
void     tb_ticks_start(void);
void     tb_ticks_stop(void);
void     tb_tick_snapshot(uint32_t *seq, uint32_t *time_us);   /* последний тик */
uint32_t tb_tick_slips(void);           /* сколько раз тик пришлось пересинхронизировать (обработчик опоздал >5 мс) */

/* Программное прерывание обработки тика: определено в app.c */
#define APP_SWI_IRQn     TIM4_IRQn

#endif
