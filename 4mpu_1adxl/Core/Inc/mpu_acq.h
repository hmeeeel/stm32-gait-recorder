/**
 * mpu_acq.h — автомат опроса четырёх MPU по тику 200 Гц (ФТ-1.2, 1.6, 1.7).
 *
 * Каждая шина (I2C1, I2C2) обслуживается своей очередью шагов, шины работают одновременно:
 *   для каждого датчика шины: FIFO_COUNT (2 байта, DMA) → решение (mpu_fifo_plan) → чтение до MPU_MAX_PKTS_PER_TICK
 *   пакетов (DMA) → следующий датчик. Процессор между шагами свободен; шаги двигает программное прерывание тика
 *   (TIM4_IRQn), которое будят TIM2 (начало тика) и завершение обмена DMA.
 * Сброс FIFO — в две фазы с паузой MPU_RESET_WAIT_MS, выдерживаемой тиками (без HAL_Delay в прерывании).
 * Цикл опроса обязан закончиться до следующего тика; иначе незавершённый обмен прерывается (счётчик cycle_overruns).
 */
#ifndef MPU_ACQ_H
#define MPU_ACQ_H

#include <stdint.h>
#include <stdbool.h>
#include "mpu_drv.h"

typedef struct {
    uint8_t      valid;          /* бит i — датчик i дал свежий достоверный пакет */
    uint8_t      res[4];         /* mpu_poll_t */
    uint8_t      npk[4];         /* младшие 4 бита: пакетов прочитано за тик; старшие: осталось в FIFO (насыщение 15) */
    uint32_t     poll_us[4];     /* время обслуживания датчика в цикле, мкс */
    uint32_t     cycle_us;       /* длительность цикла от начала тика, мкс */
    bool         forced;         /* цикл закрыт принудительно (не уложился в тик) */
    mpu_sample_t s[4];
} mpu_cycle_t;

void  mpu_acq_init(void);              /* после идентификации: раскладка датчиков по шинам; тики остановлены */
void  mpu_acq_begin(void);             /* начало цикла (новый тик) */
bool  mpu_acq_active(void);
bool  mpu_acq_service(void);           /* продвинуть шаги; true — цикл только что завершился */
void  mpu_acq_force_finish(void);      /* тик наступил, цикл не завершён: прервать незавершённые обмены */
const mpu_cycle_t *mpu_acq_result(void);
uint32_t mpu_acq_overruns(void);
void  mpu_acq_reset_stats(void);

#endif
