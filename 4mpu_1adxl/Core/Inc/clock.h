/**
 * clock.h — переключение ядра на максимальную частоту независимо от настроек CubeMX.
 * Вызывается в main.c в секции USER CODE SysInit (после SystemClock_Config, ДО MX_*_Init), поэтому вся периферия
 * инициализируется уже на новой частоте, а повторная генерация кода CubeMX вызов не стирает.
 *
 *  HSE bypass (8 МГц MCO от ST-LINK на PD0) × 9 = 72 МГц; APB1 = 36 МГц, APB2 = 72 МГц, ADC = 12 МГц, Flash 2 WS.
 *  Если HSE не запустился — HSI/2 × 16 = 64 МГц (APB1 = 32 МГц).
 */
#ifndef CLOCK_H
#define CLOCK_H

#include <stdint.h>

enum { CLK_SRC_HSI = 0, CLK_SRC_HSE = 1, CLK_SRC_FAIL = 2 };   /* значение пишется в заголовок файла */

void        clock_init_max(void);
uint8_t     clock_source(void);
const char *clock_source_name(void);

#endif
