/**
 * app_config.h — константы сборки (ТЗ «Система регистрации движения нижних конечностей…»).
 * Все числа, которые ТЗ задаёт явно, собраны здесь; ссылка на пункт ТЗ — в комментарии.
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>

/* ---------------- сборка ---------------- */
#define FW_VERSION             0x00030000u  /* 0.3.0: тактирование 72 МГц, I2C через DMA, формат файла v3 */

#ifndef ADXL_ENABLE
#define ADXL_ENABLE            1      /* Часть 2 (раздел 1 ТЗ). 0 — часть 1 работает без изменений */
#endif
#ifndef GAIT_USE_EMD
#define GAIT_USE_EMD           1      /* 1: в проекте есть MotionDriver 6.12 (см. README, шаг 4). 0: стенд без DMP */
#endif
#ifndef SD_ENABLE
#define SD_ENABLE              1      /* 0 — карты нет: SD не монтируется и не опрашивается, данные считаются и отбрасываются
                                       *     (очереди, B1, тесты m/a и консоль работают как обычно).
                                       * 1 — запись на карту. Когда карта подключена — заменить 0 на 1 (единственная правка) */
#endif
#ifndef BATT_CHECK_ENABLE
#define BATT_CHECK_ENABLE      0      /* ФТ-2.6. Включить 1 после установки делителя 1:2 на PA0 */
#endif

/* ---------------- тактирование (clock.c) ----------------
 * Прошивка сама переключает ядро на 72 МГц (HSE bypass 8 МГц от MCO ST-LINK × 9) сразу после SystemClock_Config(),
 * до инициализации периферии. Если HSE нет (перемычка SB50 разомкнута) — 64 МГц от HSI (точность ±1…2,5 %),
 * в консоль и в заголовок файла пишется источник. На 8 МГц (как было) система не успевает: см. отчёт по ошибкам. */
#define CLOCK_TRY_HSE          1      /* 0 — сразу HSI 64 МГц */
#define SYSCLK_MIN_OK_HZ       64000000u /* ниже — предупреждение при старте, запись разрешена, но потери вероятны */

/* ---------------- приоритеты прерываний (меньше число — выше приоритет) ----------------
 * 0: SysTick (таймауты HAL), I2C EV/ER и DMA I2C — короткие, должны обслуживаться без задержки (AN2824)
 * 1: ADXL345 (EXTI1) и TIM2 (время, тик)
 * 3: программное прерывание обработки тика (TIM4_IRQn): автомат опроса MPU, сборка кадра M
 * 5: USART2 (передача отладочного вывода) — ниже всех, на данные не влияет */
#define IRQ_PRIO_I2C           0u
#define IRQ_PRIO_ADXL          1u
#define IRQ_PRIO_TIM2          1u
#define IRQ_PRIO_SWI           3u
#define IRQ_PRIO_UART          5u

/* ---------------- отладочный вывод (USART2 → ST-LINK VCP) ---------------- */
#define DBG_UART_BAUD          921600u /* в терминале на ПК выставить ту же скорость */
#define DBG_TX_BUF             512u    /* кольцо передачи; передача по прерыванию, процессор не ждёт UART */
#define DBG_REC_WAIT_MS        3u      /* во время записи: сколько максимум ждать места в кольце, потом символы
                                        * отбрасываются (счётчик в 's' и в итоговом блоке файла) */
#define STATUS_PERIOD_MS       1000u   /* строка состояния во время записи */

/* ---------------- диагностика «смерти» MPU (журнал событий в консоль) ---------------- */
#ifndef DIAG_MPU_LOG
#define DIAG_MPU_LOG           1      /* 1 — отказы, сбросы FIFO, ошибки I2C печатаются в консоль; 0 — выключено */
#endif
#if DIAG_MPU_LOG
#define DIAG_RING_N            16u    /* событий в кольце (по 24 байта); если не поместилось — считается и печатается */
#else
#define DIAG_RING_N            1u
#endif
#define DIAG_SILENCE_TICKS     20u    /* датчик «жив», но новых пакетов столько тиков подряд (20 = 100 мс) → событие ТИШИНА */

/* ---------------- время ---------------- */
#define TICK_US                5000u  /* ФТ-1.2: тик 200 Гц */
#define POWER_UP_WAIT_MS       100u   /* ФТ-1.3; PS-6000 §6.3 и PS-6500: максимум времени старта 100 мс */

/* ---------------- MPU / DMP ---------------- */
#define N_MPU                  4
#define MPU_PACKET_LEN         28u    /* ФТ-1.1: 16 (кватернион) + 6 (акселерометр) + 6 (гироскоп) */
#define DMP_RATE_HZ            200u   /* Д-3; потолок DMP в MotionDriver (DMP_SAMPLE_RATE) */
#define MPU_ENABLE_DMP_GYRO_CAL 1     /* ФТ-1.1: DMP_FEATURE_GYRO_CAL входит в фиксированный набор */
#define MPU_RECHECK_PARTIAL    1      /* ФТ-1.6, уточнение: повторно читать FIFO_COUNT при остатке, не кратном 28 */
#define MPU_FIFO_BYTES_6050    1024u  /* PS-6000 §7.17 */
#define MPU_FIFO_BYTES_6500    1024u  /* eMD задаёт 1 КБ через ACCEL_CONFIG_2; PS-6500 §4.14 указывает 512 — ПРОВЕРИТЬ по RM-6500 */
/* Диапазоны и фильтр задаются явно при инициализации и пишутся в заголовок файла (анализатор масштабирует по ним).
 * Допустимо: акселерометр 2/4/8/16 g, гироскоп 250/500/1000/2000 °/с, ФНЧ 188/98/42/20/10/5 Гц (MotionDriver). */
#define MPU_ACCEL_FSR_G        2u
#define MPU_GYRO_FSR_DPS       2000u
#define MPU_LPF_HZ             42u    /* как в mpu_init() MotionDriver */
#define MPU_MAX_PKTS_PER_TICK  2u     /* пакетов за одно чтение FIFO (56 байт ≈ 1,4 мс на 400 кГц). Если в FIFO больше,
                                       * остаток читается на следующих тиках — без потерь и без выхода за период тика */
#define MPU_RESET_WAIT_MS      50u    /* пауза после FIFO_RST|DMP_RST, как в mpu_reset_fifo() MotionDriver.
                                       * Выдерживается тиками, без блокировки (раньше HAL_Delay(10) внутри прерывания) */
#define MPU_REVIVE_TICKS       40u    /* повторная попытка оживить отказавший датчик раз в 200 мс */

/* ---------------- I2C ---------------- */
/* Частота каждой шины задаётся в CubeMX (обе 400 кГц; проверено: 200 кГц на I2C1 BERR не убирает, а циклы опроса
 * перестают укладываться в 5 мс). Таймауты DMA считаются от hi2cX.Init.ClockSpeed, отдельной константы нет. */
#define I2C_TIMEOUT_MS         2u     /* ФТ-1.7: блокирующие обмены (инициализация, сброс FIFO) */
#define I2C_INIT_TIMEOUT_MS    30u    /* только при инициализации (загрузка прошивки DMP) */
#define I2C_DMA_MARGIN_US      500u   /* таймаут обмена через DMA = 2 × время передачи + этот запас */
#define I2C_RECOVER_PER_SEC    3u     /* ФТ-1.7: не более 3 попыток в секунду на шину */

/* ---------------- форматы файла (tools/FORMAT.md) ---------------- */
#define LF_FORMAT_VERSION      3u
#define LF_HEADER_BYTES        512u
#define LF_FRAME_M_BYTES       133u   /* v3: 11 + 4 × 30 + 2 */
#define LF_FRAME_A_BASE        12u    /* + 6·n */
#define LF_END_BYTES           128u   /* v3 */

/* ---------------- очереди и SD (ФТ-2.x) ---------------- */
#define QM_FRAMES              50u    /* 50 кадров M = 250 мс записи при задержке карты */
#define QM_BYTES               (QM_FRAMES * LF_FRAME_M_BYTES + 1u)  /* ≥ 512 + 1: в начале записи сюда кладётся заголовок */
#define QA_BYTES               5400u  /* 50 кадров A по 108 байт (16 отсчётов) = 250 мс; уменьшено ради RAM (в ТЗ не нормируется) */
#define PUMP_MIN_BYTES         512u   /* писать на карту, когда в очереди набрался сектор (и принудительно раз в секунду) */
#define SYNC_PERIOD_MS         1000u  /* ФТ-2.5 */
#define BATT_LOW_MV            3300u  /* порог не задан в ТЗ — подобрать под батарею */
#define BATT_DIVIDER           2u     /* ТЗ: делитель 1:2 */
#define VDDA_MV                3300u
#define SD_FAST_HZ_MAX         12000000u /* модули SD для Arduino с преобразователем уровней: консервативно */
#define SD_INIT_HZ_MAX         400000u   /* SD Physical Layer: инициализация не быстрее 400 кГц */
#define FILE_PREALLOC_BYTES    0u     /* f_expand (мера Р-3). 0 — выключено; например 64u*1024u*1024u */

/* ---------------- ADXL345 (раздел 7 ТЗ) ---------------- */
#define ADXL_BW_RATE           0x0Fu  /* 3200 Гц, LOW_POWER = 0 (ADXL табл. 7). 3200 Гц — максимум ADXL345 */
#define ADXL_DATA_FORMAT       0x0Bu  /* 4-проводный SPI, FULL_RES, ±16 g, right-justified */
#define ADXL_RANGE_G           16u
#define ADXL_LSB_PER_G         256u   /* FULL_RES: 3,9 мг/LSB при любом диапазоне. При 3200 Гц младший бит всегда 0 (даташит) */
#define ADXL_WATERMARK         16u
#define ADXL_FIFO_CTL          (0x80u | ADXL_WATERMARK)  /* stream + Samples=16 → 0x90 */
#define ADXL_INT_ENABLE        0x02u  /* watermark */
#define ADXL_MAX_ENTRIES       33u    /* 32 в FIFO + 1 в выходном фильтре (ADXL, FIFO_STATUS) */
#define ADXL_ODR_HZ            3200u
#define ADXL_SPI_MIN_HZ        2000000u /* ADXL, стр. 14: ≥ 2 МГц при 3200/1600 Гц */
#define ADXL_SPI_MAX_HZ        5000000u /* ADXL, стр. 14 */
#define ADXL_CS_GAP_US         5u     /* ADXL, стр. 21: пауза после чтения регистров данных */
#define ADXL_WDT_US            7000u  /* INT1 высокий, а обработчика не было дольше (watermark = 5 мс): фронт потерян,
                                       * прерывание вызывается программно (иначе поток ADXL остановился бы навсегда) */

#define LF_FRAME_A_MAX         (LF_FRAME_A_BASE + 6u * ADXL_MAX_ENTRIES)

#endif
