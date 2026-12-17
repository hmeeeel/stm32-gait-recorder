#include "app.h"
#include "app_config.h"
#include "sensor_config.h"
#include "hw.h"
#include "timebase.h"
#include "i2c_bus.h"
#include "mpu_logic.h"
#include "adxl345.h"
#include "sd_spi.h"
#include "logfmt.h"
#include "diag.h"
#include "mpu_acq.h"
#include "clock.h"
#include <string.h>

app_t g_app;
static uint8_t s_qm_store[QM_BYTES];
static uint8_t s_qa_store[QA_BYTES];
static uint8_t s_frame_m[LF_FRAME_M_BYTES];
static uint32_t s_last_seq;
static uint32_t s_cyc_seq, s_cyc_t_us;     /* тик и время тика, к которым относится текущий цикл опроса */

/* Запуск тиков: счётчик тиков в timebase обнуляется, поэтому и s_last_seq надо обнулить,
 * иначе первый тик после перезапуска будет принят за огромный пропуск. */
static void ticks_restart(void)
{
    tb_ticks_stop();
    s_last_seq = 0;
    mpu_acq_reset_stats();
    tb_ticks_start();
}

void app_ticks_start(void)
{
    ticks_restart();
}

/* Остановить тики и дождаться конца текущего цикла опроса: после этого шины свободны для блокирующих обменов */
static void ticks_stop(void)
{
    tb_ticks_stop();
    uint32_t t0 = HAL_GetTick();
    while (mpu_acq_active() && (uint32_t)(HAL_GetTick() - t0) < 10u) {
    }
    if (mpu_acq_active()) {
        HAL_NVIC_DisableIRQ(APP_SWI_IRQn);
        mpu_acq_force_finish();
        HAL_NVIC_EnableIRQ(APP_SWI_IRQn);
    }
}

/* Завершение цикла по тику: сводка автомата → снимок для консоли → кадр M в очередь */
static void finish_cycle(void)
{
    const mpu_cycle_t *c = mpu_acq_result();
    uint8_t any_failed = 0;

    for (int i = 0; i < 4; i++) {
        if (diag_poll((uint8_t)i, (mpu_poll_t)c->res[i], c->poll_us[i]) && !c->forced) {   /* тишина: снять регистры */
            uint32_t regs;
            uint8_t rv;
            mpu_diag_probe(&g_mpu[i], &regs, &rv);
            diag_silence_start((uint8_t)i, regs, rv);
        }
        if (g_mpu[i].state == MS_FAILED) {
            any_failed = 1;
        }
    }

    if (c->valid) {                                    /* снимок для вывода кватернионов (тест m) */
        g_app.snap_seq++;                              /* нечётное: идёт запись */
        __DMB();
        for (int i = 0; i < 4; i++) {
            if (c->valid & (1u << i)) {
                g_app.snap[i] = c->s[i];
            }
        }
        g_app.snap_mask |= c->valid;
        __DMB();
        g_app.snap_seq++;                              /* чётное: запись закончена */
    }

    if (g_app.rec_m) {
        lf_frame_m_t f;
        f.tick = (uint16_t)s_cyc_seq;
        f.state = any_failed ? LF_STATE_ERROR : LF_STATE_RECORD;
        f.event = g_app.pending_event;
        g_app.pending_event = 0;
        f.valid = c->valid;
        f.time_us = s_cyc_t_us;
        memcpy(f.s, c->s, sizeof f.s);
        for (int i = 0; i < 4; i++) {
            f.npk[i] = c->npk[i];
            f.st[i] = (uint8_t)((g_mpu[i].state & 0x03u) | ((g_mpu[i].fault & 0x0Fu) << 4));
        }
        size_t len = lf_put_frame_m(s_frame_m, &f);
        if (spsc_put(&g_app.qm, s_frame_m, (uint32_t)len)) {
            g_app.m_enqueued++;
        }
    }
    g_app.ticks_done++;

    if (c->cycle_us > g_app.tick_isr_us_max) {
        g_app.tick_isr_us_max = c->cycle_us;
    }
    if (c->cycle_us > TICK_US || c->forced) {
        diag_tick_long(c->cycle_us, c->poll_us, c->forced);   /* цикл опроса не уложился в период тика */
    }
}

/* Будит обработчик тика из прерываний I2C/DMA (приоритет 0) */
static void acq_wakeup(void)
{
    NVIC_SetPendingIRQ(APP_SWI_IRQn);
}

/* Программное прерывание обработки тика (TIM4_IRQn, приоритет IRQ_PRIO_SWI).
 * Вызывается: TIM2 — начало тика 200 Гц; завершение обмена DMA на любой шине — следующий шаг автомата. */
void TIM4_IRQHandler(void)
{
    uint32_t seq, t_us;
    tb_tick_snapshot(&seq, &t_us);

    if (seq != s_last_seq) {                           /* новый тик */
        if (seq - s_last_seq > 1u) {
            g_app.ticks_missed += seq - s_last_seq - 1u;
        }
        s_last_seq = seq;
        if (mpu_acq_active()) {                        /* предыдущий цикл не уложился в тик */
            mpu_acq_force_finish();
            finish_cycle();
        }
        adxl_watchdog(now_us());
        if (g_app.mode != REC_ADXL) {                  /* в тесте a MPU не опрашиваются */
            s_cyc_seq = seq;
            s_cyc_t_us = t_us;
            mpu_acq_begin();
        }
    }
    if (mpu_acq_active() && mpu_acq_service()) {
        finish_cycle();
    }
}

/* ------------------------------------------------------------------
 * Проверки подключения (тексты те же, что были в app_bringup)
 * ------------------------------------------------------------------ */
static bool check_mpu(void)                      /* тики должны быть остановлены */
{
    bool all_ok = true;
    mpu_setup_devices();
    uint8_t found = 0;
    for (int i = 0; i < 4; i++) {
        mpu_dev_t *d = &g_mpu[i];
        bool ok = mpu_probe(d) && mpu_dmp_start(d);
        found += ok ? 1u : 0u;
        dbg_printf("MPU%d seg%u I2C%u@0x%02X: %s WHO=0x%02X %s (fault=%u step=%u)\r\n", i, d->seg, d->bus->id,
                   d->addr, mpu_type_name(d->type), d->who, ok ? "OK" : "ОШИБКА", d->fault, d->init_step);
        all_ok = all_ok && ok;
        diag_flush(0);                                   /* события этого датчика (ошибки I2C и т.п.) */
    }
    for (int i = 0; i < 4; i++) {
        mpu_reset_counters(&g_mpu[i]);
    }
    mpu_acq_init();
    diag_reset_stats();
    g_app.mpu_found = found;
    g_app.mpu_ok = all_ok ? 1u : 0u;
    return all_ok;
}

static bool check_adxl(bool verbose)             /* adxl_stop() вызывает вызывающий */
{
#if ADXL_ENABLE
    bool ok = adxl_init();
    if (verbose || !ok) {
        dbg_printf("ADXL345: %s DEVID=0x%02X BW_RATE=0x%02X DATA_FORMAT=0x%02X FIFO_CTL=0x%02X INT_EN=0x%02X SPI1=%lu Гц fault=%u\r\n",
                   ok ? "OK" : "ОШИБКА", g_adxl.devid, g_adxl.bw_rate, g_adxl.data_format, g_adxl.fifo_ctl,
                   g_adxl.int_enable, (unsigned long)g_adxl.spi_hz, g_adxl.fault);
    }
#else
    bool ok = true;
    (void)verbose;
#endif
    g_app.adxl_ok = ok ? 1u : 0u;
    return ok;
}

bool app_check_sd(void)
{
#if !SD_ENABLE
    dbg_printf("SD: отключена (SD_ENABLE=0), данные не сохраняются\r\n");
    g_app.sd_ok = 1u;
    return true;
#else
    bool ok = rec_sd_mount();
    dbg_printf("SD: %s, SPI2=%lu Гц, секторов=%lu\r\n", ok ? "OK" : "ОШИБКА", (unsigned long)sd_spi_hz(),
               (unsigned long)sd_sector_count());
    g_app.sd_ok = ok ? 1u : 0u;
    return ok;
#endif
}

void app_update_state(void)
{
    g_app.rec_state = (g_app.mpu_ok && g_app.adxl_ok && g_app.sd_ok) ? RS_READY : RS_FAULT;
}

void app_idle(void)
{
    ticks_stop();
    adxl_stop();
    g_app.rec_m = 0;
    g_app.rec_a = 0;
    g_app.mode = REC_BOTH;
}

bool app_start_mpu(bool full_check)
{
    ticks_stop();
    bool ok;
    if (full_check) {
        ok = check_mpu();                        /* повторная идентификация и запуск DMP, с печатью */
    } else {
        /* во время простоя FIFO переполнился: чистим до запуска опроса (одна пауза 50 мс на все датчики) */
        ok = g_app.mpu_ok != 0u && mpu_flush_all();
        diag_flush(0);
        if (!ok) {
            g_app.mpu_ok = 0u;
        }
    }
    if (ok) {
        mpu_acq_init();
        ticks_restart();
    }
    return ok;
}

bool app_start_adxl(bool verbose)
{
    adxl_stop();                                 /* adxl_init() сбросит FIFO и заново включит EXTI1 */
    return check_adxl(verbose);
}

/* ------------------------------------------------------------------
 * Инициализация: только идентификация датчиков, опрос не запускается
 * ------------------------------------------------------------------ */
void app_bringup(void)
{
    app_idle();
    HAL_Delay(POWER_UP_WAIT_MS);                 /* пауза после подачи питания */

    dbg_printf("Идентификация датчиков:\r\n");
    check_mpu();
    check_adxl(true);
    app_check_sd();
    app_idle();                                  /* adxl_init() включил прерывание — снова выключаем */
    app_update_state();

    dbg_printf("Найдено: MPU %u из 4, ADXL345 %s, SD %s. Датчики не опрашиваются до команды.\r\n",
               (unsigned)g_app.mpu_found, g_app.adxl_ok ? "да" : "НЕТ", SD_ENABLE ? (g_app.sd_ok ? "да" : "НЕТ") : "отключена");
    dbg_printf("Настройки: MPU DMP %u Гц, акселерометр ±%u g, гироскоп ±%u °/с, ФНЧ %u Гц; ADXL345 %u Гц, ±%u g\r\n",
               (unsigned)DMP_RATE_HZ, (unsigned)MPU_ACCEL_FSR_G, (unsigned)MPU_GYRO_FSR_DPS, (unsigned)MPU_LPF_HZ,
               (unsigned)ADXL_ODR_HZ, (unsigned)ADXL_RANGE_G);
    dbg_printf("Шины: I2C1 %lu кГц, I2C2 %lu кГц\r\n", (unsigned long)(hi2c1.Init.ClockSpeed / 1000u),
               (unsigned long)(hi2c2.Init.ClockSpeed / 1000u));
    dbg_printf("Команды: m — читать MPU 10 с, a — читать ADXL 10 с, B1 — запись обоих (старт/стоп)\r\n");
    dbg_printf("         s — статус, r — повторная идентификация, x — тест SD, t — время, h — помощь\r\n");
    if (g_app.rec_state != RS_READY) {
        dbg_printf("B1 недоступна: опознаны не все датчики или SD. Для m нужны все 4 MPU, для a — ADXL345\r\n");
    }
}

void app_init(void)
{
    diag_stack_paint();                          /* измерение запаса стека: смотреть командой 's' */
    memset(&g_app, 0, sizeof g_app);
    spsc_init(&g_app.qm, s_qm_store, sizeof s_qm_store);
    spsc_init(&g_app.qa, s_qa_store, sizeof s_qa_store);
    g_app.mode = REC_BOTH;

    adxl_sink_t sink = { &g_app.qa, &g_app.rec_a };
    adxl_bind(&sink);

    hw_init();                                   /* в том числе отладочный UART: скорость DBG_UART_BAUD */
    i2cb_init_buses();
    i2cb_set_async_hook(acq_wakeup);
    if (!tb_init()) {
        dbg_printf("Тактовая частота TIM2 не кратна 1 МГц: проверьте дерево тактирования\r\n");
        g_app.rec_state = RS_FAULT;
        return;
    }
    dbg_printf("\r\n=== Gait recorder v%u.%u.%u, SYSCLK=%lu Гц (%s), APB1=%lu, APB2=%lu, формат файла v%u ===\r\n",
               (unsigned)(FW_VERSION >> 16), (unsigned)((FW_VERSION >> 8) & 0xFFu), (unsigned)(FW_VERSION & 0xFFu),
               (unsigned long)SystemCoreClock, clock_source_name(), (unsigned long)HAL_RCC_GetPCLK1Freq(),
               (unsigned long)HAL_RCC_GetPCLK2Freq(), (unsigned)LF_FORMAT_VERSION);
    if (SystemCoreClock < SYSCLK_MIN_OK_HZ) {
        dbg_printf("ВНИМАНИЕ: частота ядра ниже %lu Гц — опрос и запись на SD не успеют, данные будут теряться\r\n",
                   (unsigned long)SYSCLK_MIN_OK_HZ);
    }
    rec_init();
    app_bringup();
}

void app_loop(void)
{
    rec_task();
}
