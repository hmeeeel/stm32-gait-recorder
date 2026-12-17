/**
 * mpu_drv.h — драйвер четырёх MPU (6500/6050) с DMP. Инициализация идёт через MotionDriver 6.12 (две копии,
 * по одной на тип чипа, см. emd_wrap/), рабочий опрос FIFO — автомат mpu_acq.c (асинхронно, через DMA).
 * Здесь — идентификация, загрузка DMP, сброс FIFO (ФТ-1.1, 1.6, 1.10) и блокирующая диагностика.
 */
#ifndef MPU_DRV_H
#define MPU_DRV_H

#include <stdint.h>
#include <stdbool.h>
#include "i2c_bus.h"
#include "logfmt.h"

enum { MS_ABSENT = 0, MS_OK = 1, MS_FAILED = 2 };

/* Коды отказа (поле mpu_fail итогового блока) */
enum {
    MF_NONE = 0, MF_NO_RESP = 1, MF_BAD_WHO = 2, MF_TYPE = 3, MF_DMP_INIT = 4,
    MF_PKT_LEN = 5, MF_BUS = 6, MF_DESYNC = 7, MF_NO_EMD = 8
};

/* Регистры MPU-6000/6050/6500, нужные при опросе */
#define MPU_R_FIFO_COUNT_H  0x72u
#define MPU_R_FIFO_R_W      0x74u
#define MPU_R_WHO_AM_I      0x75u

typedef struct {
    i2c_bus_t *bus;
    uint8_t  addr, seg, expect;
    uint8_t  type;               /* CHIP_6500 / CHIP_6050 (по WHO_AM_I) */
    uint8_t  who;
    uint8_t  state;              /* MS_* */
    uint8_t  fault;              /* MF_* — последний отказ */
    uint8_t  init_step;          /* код шага инициализации eMD, на котором остановились */
    uint8_t  rst_wait;           /* > 0: идёт сброс FIFO, осталось тиков до второй фазы */
    uint16_t fifo_cap;
    uint32_t revive_tick;        /* счётчик тиков до следующей попытки оживить датчик */
    /* счётчики сеанса (ФТ-1.2, 1.6, 1.7) */
    uint32_t c_pkts, c_empty, c_dropped, c_fiforst, c_partial, c_buserr, c_badq;
} mpu_dev_t;

typedef enum { MP_NEW = 0, MP_EMPTY, MP_FAIL } mpu_poll_t;

extern mpu_dev_t g_mpu[4];

void       mpu_setup_devices(void);                 /* таблица из sensor_config.h */
bool       mpu_probe(mpu_dev_t *d);                  /* WHO_AM_I → тип, проверка с конфигом */
bool       mpu_dmp_start(mpu_dev_t *d);              /* загрузка DMP, диапазоны, 200 Гц, проверка длины пакета */
void       mpu_reset_counters(mpu_dev_t *d);

/* Сброс FIFO при включённом DMP (последовательность mpu_reset_fifo() MotionDriver) в две фазы, чтобы не ждать
 * MPU_RESET_WAIT_MS внутри прерывания: begin — остановить FIFO и DMP и подать FIFO_RST|DMP_RST; через паузу end —
 * снова включить. Блокирующие обмены; вызывать, когда шина датчика свободна. */
bool       mpu_reset_begin(mpu_dev_t *d);
bool       mpu_reset_end(mpu_dev_t *d);
uint8_t    mpu_reset_last_step(void);                /* шаг сброса с ошибкой (0 — без ошибок), для журнала */
bool       mpu_flush_all(void);                      /* перед стартом опроса: сброс FIFO у всех исправных; тики остановлены */

/* Диагностика: прочитать USER_CTRL, PWR_MGMT_1, INT_ENABLE, FIFO_EN (по байту, младший — USER_CTRL).
 * valid — маска успешно прочитанных. При DIAG_MPU_LOG = 0 ничего не читает. */
void       mpu_diag_probe(mpu_dev_t *d, uint32_t *packed, uint8_t *valid);
const char *mpu_type_name(uint8_t type);

#endif
