/**
 * hw.h — выводы, светодиоды, кнопки, задержка в микросекундах, отладочный вывод (USART2).
 * Назначение выводов — раздел 3 ТЗ.
 */
#ifndef HW_H
#define HW_H

#include <stdint.h>
#include <stdbool.h>
#include "stm32f1xx_hal.h"
#include "app_config.h"

/* Дескрипторы, которые создаёт CubeMX (main.c / периферийные файлы) */
extern I2C_HandleTypeDef  hi2c1, hi2c2;
extern SPI_HandleTypeDef  hspi1, hspi2;
extern UART_HandleTypeDef huart2;
extern RTC_HandleTypeDef  hrtc;
#if BATT_CHECK_ENABLE
extern ADC_HandleTypeDef  hadc1;     /* ADC1 IN0 (PA0): только если BATT_CHECK_ENABLE = 1 */
#endif

#define LED_G_PORT      GPIOC
#define LED_G_PIN       GPIO_PIN_0
#define LED_R_PORT      GPIOC
#define LED_R_PIN       GPIO_PIN_1
#define BTN_START_PORT  GPIOC        /* B1 на плате, активный уровень 0 */
#define BTN_START_PIN   GPIO_PIN_13
#define BTN_MARK_PORT   GPIOC        /* внешняя кнопка метки, подтяжка вверх, активный 0 */
#define BTN_MARK_PIN    GPIO_PIN_8
#define ADXL_CS_PORT    GPIOA
#define ADXL_CS_PIN     GPIO_PIN_4
#define ADXL_INT_PORT   GPIOB
#define ADXL_INT_PIN    GPIO_PIN_1
#define SD_CS_PORT      GPIOB
#define SD_CS_PIN       GPIO_PIN_12

void hw_init(void);                       /* GPIO, DWT, приоритет SysTick */
void delay_us(uint32_t us);               /* на DWT->CYCCNT, можно из прерываний */
void led_green(bool on);
void led_red(bool on);
bool btn_start_raw(void);                 /* true = нажата */
bool btn_mark_raw(void);
/* Отладочный вывод: строка кладётся в кольцо DBG_TX_BUF, передаёт прерывание USART2 (процессор не ждёт UART).
 * Режим «блокирующий» (простой, инициализация): если места нет — ждать, вывод не теряется.
 * Режим записи (dbg_set_blocking(false)): ждать не дольше DBG_REC_WAIT_MS, затем символы отбрасываются и считаются.
 * Вызывать только из главного цикла и инициализации (не из прерываний). */
void dbg_init(void);                      /* после MX_USART2_UART_Init: скорость DBG_UART_BAUD, прерывание передачи */
void dbg_printf(const char *fmt, ...);
void dbg_set_blocking(bool on);
bool dbg_is_blocking(void);
uint32_t dbg_tx_free(void);               /* свободно байт в кольце */
uint32_t dbg_tx_dropped(void);            /* отброшено байт с начала работы */
void dbg_wait_idle(uint32_t timeout_ms);  /* дождаться, пока всё уйдёт в UART */
bool dbg_getc(uint8_t *c);                /* приём без HAL: HAL_UART_Receive при таймауте гасит TXEIE */
uint32_t spi_pick_prescaler(uint32_t pclk_hz, uint32_t max_hz, uint32_t *actual_hz); /* значение SPI_BAUDRATEPRESCALER_x */

#endif
