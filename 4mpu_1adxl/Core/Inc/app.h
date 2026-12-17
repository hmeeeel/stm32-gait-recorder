/**
 * app.h — точка входа приложения. В main.c (USER CODE) вызываются только app_init() и app_loop().
 */
#ifndef APP_H
#define APP_H

#include <stdint.h>
#include <stdbool.h>
#include "spsc.h"
#include "mpu_drv.h"       /* тянет i2c_bus.h и logfmt.h (mpu_sample_t, LF_MODE_*) */

typedef enum {
    RS_FAULT = 0,      /* не удалось поднять датчики/карту: красный светодиод, запись по B1 не начинается */
    RS_READY,          /* готово, ждём B1 (или команду m / a) */
    RS_RECORD,         /* запись (B1 или 10-секундный тест m / a) */
    RS_CLOSE           /* завершение файла */
} rec_state_t;

/* Какие датчики сейчас пишутся. Значения совпадают с байтом режима в заголовке файла. */
typedef enum {
    REC_BOTH = LF_MODE_BOTH,   /* запись по B1: MPU + ADXL */
    REC_MPU  = LF_MODE_MPU,    /* тест m: только MPU */
    REC_ADXL = LF_MODE_ADXL    /* тест a: только ADXL */
} rec_mode_t;

typedef struct {
    volatile uint8_t rec_state;
    volatile uint8_t mode;            /* rec_mode_t; в REC_ADXL обработчик тика не опрашивает MPU */
    volatile uint8_t rec_m;           /* 1 — обработчик тика кладёт кадры M в очередь */
    volatile uint8_t rec_a;           /* 1 — обработчик ADXL кладёт кадры A в очередь */
    volatile uint8_t pending_event;   /* событие для кадра M (метка PC8) */
    uint8_t     mpu_ok, adxl_ok, sd_ok;       /* результат последней идентификации / проверки подключения */
    uint8_t     mpu_found;                    /* сколько MPU из 4 опознано и инициализировано */
    spsc_t      qm, qa;
    /* Последний достоверный отсчёт каждого MPU — для вывода кватернионов в тесте m.
     * Пишет обработчик тика; seqlock: нечётный snap_seq — запись идёт, читать нельзя. */
    volatile uint32_t snap_seq;
    volatile uint8_t  snap_mask;      /* бит i — MPU i хоть раз дал достоверный пакет */
    mpu_sample_t snap[4];
    volatile uint32_t ticks_missed;   /* тики, обработчик которых не успел */
    volatile uint32_t ticks_done;
    volatile uint32_t tick_isr_us_max;  /* самый долгий цикл опроса MPU (от начала тика до готового кадра), мкс */
    volatile uint32_t m_enqueued;
} app_t;

extern app_t g_app;

void app_init(void);       /* после MX_*_Init(), перед основным циклом */
void app_loop(void);       /* вызывать в while(1) */
void app_bringup(void);    /* полная (пере)инициализация датчиков и карты; доступна и по команде 'r' */

/* После включения (и по команде 'r') датчики только ИДЕНТИФИЦИРУЮТСЯ и инициализируются, но НЕ опрашиваются.
 * Опрос (чтение данных) запускают команды m / a и кнопка B1; по окончании app_idle() его снова останавливает. */
bool app_start_mpu(bool full_check);   /* true — полная проверка с печатью (тест m); false — быстрый старт (B1): сброс FIFO */
bool app_start_adxl(bool verbose);     /* повторная настройка ADXL345 и включение прерывания */
void app_idle(void);                   /* остановить тики и прерывание ADXL: датчики не опрашиваются */
void app_ticks_start(void);            /* тики без опроса MPU (тест a): нужны сторожу ADXL */
bool app_check_sd(void);
void app_update_state(void);    /* FAULT/READY по mpu_ok && adxl_ok && sd_ok; не вызывать во время записи */

/* для recorder.c / selftest.c */
void rec_init(void);
void rec_task(void);
bool rec_sd_mount(void);
void selftest_sd(void);
void print_status(void);
uint8_t *rec_scratch(void);          /* общий буфер 1024 байта (только когда запись не идёт) */
uint32_t rtc_fattime(void);          /* вызывать из get_fattime() в fatfs.c */

#endif
