/**
 * recorder.c — главный цикл: кнопки, светодиоды, автомат сеанса, запись на SD (FatFs), команды по UART.
 * Прерывания только кладут кадры в очереди; здесь (в главном цикле) очереди пишутся на карту прямо из своей памяти
 * (без промежуточной копии): голова очереди всегда стоит на границе кадра, поэтому в файл попадают целые кадры.
 *
 * Режимы записи:
 *   B1      — запись MPU + ADXL, старт и стоп по кнопке, без калибровки;
 *   m / a   — 10-секундный тест: проверка подключения, запись на карту только MPU (m) или только ADXL (a),
 *             вывод в консоль раз в секунду и итог. B1 во время теста — досрочный стоп.
 * Во всех режимах раз в секунду печатается строка состояния (частоты, заполнение очередей, потери, задержка карты).
 */
#include "app.h"
#include "app_config.h"
#include "sensor_config.h"
#include "hw.h"
#include "timebase.h"
#include "adxl345.h"
#include "i2c_bus.h"
#include "sd_spi.h"
#include "logfmt.h"
#include "diag.h"
#include "mpu_acq.h"
#include "clock.h"
#include "ff.h"
#include <stdio.h>
#include <string.h>

#if (defined(FF_USE_EXPAND) && FF_USE_EXPAND) || (defined(_USE_EXPAND) && _USE_EXPAND)
#define HAVE_F_EXPAND 1
#else
#define HAVE_F_EXPAND 0
#endif

_Static_assert(QM_BYTES > LF_HEADER_BYTES + LF_FRAME_M_BYTES, "очередь M должна вмещать заголовок файла");
_Static_assert(QM_BYTES >= 1024u, "rec_scratch(): тесту SD нужен 1 КБ");

#define TEST_DURATION_MS   10000u
#define TEST_PRINT_MS      1000u

/* Объекты FatFs уже созданы CubeMX в fatfs.c (≈1,1 КБ RAM). Своя вторая пара не нужна: она не помещается в 20 КБ RAM. */
extern FATFS USERFatFS;
extern FIL   USERFile;
#define s_fs   USERFatFS
#define s_file USERFile
static bool  s_file_open;
static char  s_name[32];

/* Общий буфер ≥ 1024 байт для теста SD, когда запись не идёт: память очереди M (своего буфера на 1 КБ нет — RAM) */
uint8_t *rec_scratch(void) { return g_app.qm.buf; }

static uint32_t s_bytes_written;
static uint8_t  s_end_reason;
static bool     s_err_latched;
static uint32_t s_t_sync_ms;
static uint8_t  s_mark_toggle;
static bool     s_sd_error;
static uint32_t s_sd_max_ms;              /* самая долгая операция с картой за сеанс (f_write / f_sync) */

/* Окно измерения частоты: начало — момент сброса счётчиков в start_recording(), конец — момент стопа */
static uint32_t s_t0_us, s_t0_smp;
static uint32_t s_stop_us, s_stop_smp, s_stop_pk[4];

typedef struct {
    bool     active;
    uint8_t  mode;                        /* REC_MPU или REC_ADXL */
    uint8_t  sec;
    uint32_t t_end_ms, next_ms;
} test_t;
static test_t s_test;

/* Строка состояния раз в секунду (все режимы записи) */
typedef struct {
    uint32_t next_ms, sec;
    uint32_t us, ticks, missed, smp, pk[4], empty[4], rst[4], qm_drop, qa_drop, overruns;
} status_t;
static status_t s_st;

/* ------------------------------------------------------------------ RTC */
uint32_t rtc_fattime(void)
{
    RTC_TimeTypeDef t;
    RTC_DateTypeDef d;
    HAL_RTC_GetTime(&hrtc, &t, RTC_FORMAT_BIN);
    HAL_RTC_GetDate(&hrtc, &d, RTC_FORMAT_BIN);
    uint32_t year = 2000u + d.Year;
    return ((year - 1980u) << 25) | ((uint32_t)d.Month << 21) | ((uint32_t)d.Date << 16) |
           ((uint32_t)t.Hours << 11) | ((uint32_t)t.Minutes << 5) | ((uint32_t)t.Seconds >> 1);
}

/* prefix: "" — запись по B1, "M" / "A" — тесты (имя ≤ 18 символов, LFN ≤ 20 в ffconf) */
static void make_name(char *dst, size_t n, const char *prefix)
{
    RTC_TimeTypeDef t;
    RTC_DateTypeDef d;
    HAL_RTC_GetTime(&hrtc, &t, RTC_FORMAT_BIN);
    HAL_RTC_GetDate(&hrtc, &d, RTC_FORMAT_BIN);
    snprintf(dst, n, "%s%02u%02u%02u_%02u%02u%02u.bin", prefix, (unsigned)(d.Year % 100u), (unsigned)d.Month,
             (unsigned)d.Date, (unsigned)t.Hours, (unsigned)t.Minutes, (unsigned)t.Seconds);
}

static bool set_time_from_text(const char *s)      /* "YYMMDDHHMMSS" */
{
    unsigned v[6];
    if (strlen(s) < 12u) {
        return false;
    }
    for (int i = 0; i < 6; i++) {
        if (s[2 * i] < '0' || s[2 * i] > '9' || s[2 * i + 1] < '0' || s[2 * i + 1] > '9') {
            return false;
        }
        v[i] = (unsigned)((s[2 * i] - '0') * 10 + (s[2 * i + 1] - '0'));
    }
    RTC_DateTypeDef d = {0};
    RTC_TimeTypeDef t = {0};
    d.Year = (uint8_t)v[0];
    d.Month = (uint8_t)v[1];
    d.Date = (uint8_t)v[2];
    d.WeekDay = RTC_WEEKDAY_MONDAY;
    t.Hours = (uint8_t)v[3];
    t.Minutes = (uint8_t)v[4];
    t.Seconds = (uint8_t)v[5];
    return HAL_RTC_SetTime(&hrtc, &t, RTC_FORMAT_BIN) == HAL_OK && HAL_RTC_SetDate(&hrtc, &d, RTC_FORMAT_BIN) == HAL_OK;
}

/* ------------------------------------------------------------------ батарея */
static uint32_t batt_mv(void)
{
#if BATT_CHECK_ENABLE
    HAL_ADC_Start(&hadc1);
    uint32_t mv = 0;
    if (HAL_ADC_PollForConversion(&hadc1, 5) == HAL_OK) {
        mv = (HAL_ADC_GetValue(&hadc1) * VDDA_MV / 4095u) * BATT_DIVIDER;
    }
    HAL_ADC_Stop(&hadc1);
    return mv;
#else
    return 0;
#endif
}

/* ------------------------------------------------------------------ карта и файл */
bool rec_sd_mount(void)
{
#if SD_ENABLE
    (void)f_mount(NULL, "", 0);                           /* снять прежнее монтирование (повторная инициализация) */
    FRESULT r = f_mount(&s_fs, "", 1);
    if (r != FR_OK) {
        dbg_printf("f_mount: %d, SD err=%lu\r\n", (int)r, (unsigned long)sd_last_error());
        return false;
    }
    return true;
#else
    return true;                                          /* карта отключена переключателем SD_ENABLE */
#endif
}

static void build_header(lf_header_t *h, uint8_t mode)
{
    memset(h, 0, sizeof *h);
    h->n_mpu = 4;
    h->mode = mode;
    h->clk_src = clock_source();
    h->fw_version = FW_VERSION;
    h->sysclk_hz = SystemCoreClock;
    h->tick_us = TICK_US;
    h->start_fattime = rtc_fattime();
    for (int i = 0; i < 4; i++) {
        mpu_desc_t *m = &h->mpu[i];
        m->bus = g_mpu[i].bus->id;
        m->addr = g_mpu[i].addr;
        m->seg = g_mpu[i].seg;
        m->type = g_mpu[i].type;
        m->who = g_mpu[i].who;
        m->mode = LF_MPU_MODE_DMP6Q;
        m->state = g_mpu[i].state;
        m->rate_hz = DMP_RATE_HZ;
        m->accel_fsr_g = MPU_ACCEL_FSR_G;
        m->gyro_fsr_dps = MPU_GYRO_FSR_DPS;
        m->lpf_hz = MPU_LPF_HZ;
        memcpy(h->mount[i], MPU_CFG[i].mount, 9);
    }
    h->adxl_present = g_adxl.present ? 1u : 0u;
    h->adxl_devid = g_adxl.devid;
    h->adxl_bw_rate = g_adxl.bw_rate;
    h->adxl_data_format = g_adxl.data_format;
    h->adxl_fifo_ctl = g_adxl.fifo_ctl;
    h->adxl_int_enable = g_adxl.int_enable;
    h->adxl_odr_hz = ADXL_ODR_HZ;
    h->adxl_range_g = ADXL_RANGE_G;
    h->adxl_lsb_per_g = ADXL_LSB_PER_G;
    memcpy(h->adxl_mount, ADXL_MOUNT, 9);
}

static bool file_write(const uint8_t *p, uint32_t n)
{
#if !SD_ENABLE
    (void)p;
    s_bytes_written += n;                                 /* карты нет: данные считаются и отбрасываются */
    return true;
#else
    UINT bw = 0;
    uint32_t t0 = HAL_GetTick();
    FRESULT r = f_write(&s_file, p, n, &bw);
    uint32_t dt = HAL_GetTick() - t0;
    if (dt > s_sd_max_ms) {
        s_sd_max_ms = dt;
    }
    if (r != FR_OK || bw != n) {
        s_end_reason = (r == FR_OK) ? 2u : 1u;          /* 2: карта заполнена, 1: ошибка карты */
        s_sd_error = true;
        dbg_printf("f_write: r=%d bw=%u/%lu\r\n", (int)r, (unsigned)bw, (unsigned long)n);
        return false;
    }
    s_bytes_written += n;
    return true;
#endif
}

static bool file_sync(void)
{
#if !SD_ENABLE
    return true;
#else
    uint32_t t0 = HAL_GetTick();
    bool ok = f_sync(&s_file) == FR_OK;
    uint32_t dt = HAL_GetTick() - t0;
    if (dt > s_sd_max_ms) {
        s_sd_max_ms = dt;
    }
    return ok;
#endif
}

/* Записать содержимое очереди: всё, что в ней было на момент вызова (целые кадры). force — даже неполный сектор. */
static uint32_t pump_queue(spsc_t *q, bool force)
{
    uint32_t used = spsc_used(q);
    if (used == 0u || (!force && used < PUMP_MIN_BYTES)) {
        return 0;
    }
    uint32_t total = 0;
    while (used > 0u && !s_sd_error) {
        const uint8_t *p;
        uint32_t n = spsc_linear(q, &p);                  /* до конца буфера или до головы */
        if (n > used) {
            n = used;
        }
        if (!file_write(p, n)) {
            break;
        }
        spsc_consume(q, n);
        used -= n;
        total += n;
    }
    return total;
}

static void pump_all(bool force)
{
    /* Сначала M: в начале записи там лежит заголовок файла (он обязан идти первым) */
    for (int guard = 0; guard < 8; guard++) {
        uint32_t w = pump_queue(&g_app.qm, force);
        w += pump_queue(&g_app.qa, force);
        if (w == 0u || s_sd_error) {
            break;
        }
    }
}

static bool open_session_file(const char *prefix)
{
#if !SD_ENABLE
    (void)prefix;
    strcpy(s_name, "(SD отключена)");                     /* файла нет; имя нужно только для сообщений */
    return true;
#else
    make_name(s_name, sizeof s_name, prefix);
    FRESULT r = f_open(&s_file, s_name, FA_CREATE_NEW | FA_WRITE);
    if (r != FR_OK) {
        dbg_printf("f_open %s: %d\r\n", s_name, (int)r);        /* FR_EXIST: файл с таким именем уже есть */
        return false;
    }
    s_file_open = true;
#if HAVE_F_EXPAND
    if (FILE_PREALLOC_BYTES) {
        (void)f_expand(&s_file, FILE_PREALLOC_BYTES, 1);
    }
#endif
    return true;
#endif
}

static void status_snapshot(void)
{
    s_st.us = now_us();
    s_st.ticks = g_app.ticks_done;
    s_st.missed = g_app.ticks_missed;
    s_st.smp = g_adxl.samples;
    s_st.qm_drop = g_app.qm.dropped;
    s_st.qa_drop = g_app.qa.dropped;
    s_st.overruns = mpu_acq_overruns();
    for (int i = 0; i < 4; i++) {
        s_st.pk[i] = g_mpu[i].c_pkts;
        s_st.empty[i] = g_mpu[i].c_empty;
        s_st.rst[i] = g_mpu[i].c_fiforst;
    }
}

/* Запись начинается в момент нажатия: заголовок кладётся в очередь M, включаются флаги записи (кадры копятся
 * в очередях), и только потом открывается файл. Пока файл открывается, данные не теряются (очереди держат ≈ 250 мс);
 * если открытие дольше — потери видны в m_dropped / a_dropped. */
static bool start_recording(uint8_t mode)
{
    lf_header_t h;
    const char *prefix = (mode == REC_MPU) ? "M" : (mode == REC_ADXL) ? "A" : "";

    s_sd_error = false;
    s_end_reason = 0;
    s_bytes_written = 0;
    s_sd_max_ms = 0;
    s_stop_us = 0;
    g_app.mode = mode;                                    /* обработчик тика должен знать режим до флагов */
    build_header(&h, mode);

    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    spsc_reset(&g_app.qm);
    spsc_reset(&g_app.qa);
    uint8_t *hp = spsc_claim(&g_app.qm, LF_HEADER_BYTES); /* очередь пуста: место непрерывно с начала */
    if (hp) {                                             /* всегда так: QM_BYTES > 512 (проверка при сборке) */
        (void)lf_put_header(hp, &h);
        spsc_commit(&g_app.qm, LF_HEADER_BYTES);
    }
    for (int i = 0; i < 4; i++) {
        mpu_reset_counters(&g_mpu[i]);
    }
    adxl_reset_counters();
    diag_reset_stats();
    mpu_acq_reset_stats();
    g_app.ticks_missed = 0;
    g_app.ticks_done = 0;
    g_app.tick_isr_us_max = 0;
    g_app.m_enqueued = 0;
    g_app.pending_event = 0;
    s_t0_us = now_us();                                   /* начало окна измерения частоты */
    s_t0_smp = g_adxl.samples;
    g_app.rec_m = (mode != REC_ADXL) ? 1u : 0u;           /* с этого момента кадры идут в очереди */
    g_app.rec_a = (mode != REC_MPU) ? 1u : 0u;
    __set_PRIMASK(pm);

    s_mark_toggle = 0;
    g_app.rec_state = RS_RECORD;
    dbg_set_blocking(false);                              /* дальше вывод в консоль не может задержать запись */

    if (!open_session_file(prefix)) {
        g_app.rec_m = 0;
        g_app.rec_a = 0;
        g_app.mode = REC_BOTH;
        dbg_set_blocking(true);
        app_update_state();
        s_err_latched = true;
        return false;
    }
    pump_all(true);                                       /* заголовок — первым, сразу */
    if (s_sd_error || !file_sync()) {
        s_end_reason = 1;
        s_sd_error = true;
    }
    s_t_sync_ms = HAL_GetTick();
    memset(&s_st, 0, sizeof s_st);
    status_snapshot();
    s_st.us = s_t0_us;
    s_st.next_ms = HAL_GetTick() + STATUS_PERIOD_MS;
    dbg_printf("ЗАПИСЬ (%s): %s\r\n", (mode == REC_MPU) ? "только MPU" : (mode == REC_ADXL) ? "только ADXL" : "MPU + ADXL",
               s_name);
    return true;
}

/* Строка состояния (раз в секунду во время записи). Две короткие строки ≤ 256 байт каждая. */
static void status_print(void)
{
    status_t prev = s_st;
    status_snapshot();
    uint32_t dus = s_st.us - prev.us;
    if (dus == 0u) dus = 1u;
    s_st.sec = prev.sec + 1u;
    s_st.next_ms = prev.next_ms + STATUS_PERIOD_MS;
#define RATE(cur, old) ((uint32_t)(((uint64_t)((cur) - (old)) * 1000000u + dus / 2u) / dus))
    uint32_t qm_pct = (spsc_used(&g_app.qm) * 100u) / g_app.qm.size;
    uint32_t qa_pct = (spsc_used(&g_app.qa) * 100u) / g_app.qa.size;
    uint32_t qm_pk = (g_app.qm.peak * 100u) / g_app.qm.size;
    uint32_t qa_pk = (g_app.qa.peak * 100u) / g_app.qa.size;
    if (g_app.mode != REC_ADXL) {
        dbg_printf("[%lus] MPU пак/с %lu %lu %lu %lu | пуст %lu %lu %lu %lu | сбр %lu %lu %lu %lu | тик/с %lu, пропуск %lu, "
                   "цикл макс %lu мкс, прерв %lu\r\n",
                   (unsigned long)s_st.sec, (unsigned long)RATE(s_st.pk[0], prev.pk[0]),
                   (unsigned long)RATE(s_st.pk[1], prev.pk[1]), (unsigned long)RATE(s_st.pk[2], prev.pk[2]),
                   (unsigned long)RATE(s_st.pk[3], prev.pk[3]), (unsigned long)(s_st.empty[0] - prev.empty[0]),
                   (unsigned long)(s_st.empty[1] - prev.empty[1]), (unsigned long)(s_st.empty[2] - prev.empty[2]),
                   (unsigned long)(s_st.empty[3] - prev.empty[3]), (unsigned long)(s_st.rst[0] - prev.rst[0]),
                   (unsigned long)(s_st.rst[1] - prev.rst[1]), (unsigned long)(s_st.rst[2] - prev.rst[2]),
                   (unsigned long)(s_st.rst[3] - prev.rst[3]), (unsigned long)RATE(s_st.ticks, prev.ticks),
                   (unsigned long)(s_st.missed - prev.missed), (unsigned long)g_app.tick_isr_us_max,
                   (unsigned long)(s_st.overruns - prev.overruns));
    }
    dbg_printf("[%lus] ADXL %lu Гц ovr %lu wdt %lu | очередь M %lu%% (пик %lu%%) A %lu%% (пик %lu%%) | потеряно M %lu A %lu | "
               "SD макс %lu мс%s\r\n",
               (unsigned long)s_st.sec, (unsigned long)(g_app.rec_a ? RATE(s_st.smp, prev.smp) : 0u),
               (unsigned long)g_adxl.overrun, (unsigned long)g_adxl.wdt_kicks, (unsigned long)qm_pct,
               (unsigned long)qm_pk, (unsigned long)qa_pct, (unsigned long)qa_pk,
               (unsigned long)(s_st.qm_drop - prev.qm_drop), (unsigned long)(s_st.qa_drop - prev.qa_drop),
               (unsigned long)s_sd_max_ms, (dbg_tx_dropped() != 0u) ? " | консоль теряет символы" : "");
#undef RATE
}

/* Начало завершения: с этого момента новые кадры в очереди не попадают.
 * Одновременно фиксируются счётчики для итога теста (до записи на карту, которая идёт дальше). */
static void begin_close(void)
{
    s_stop_us = now_us();
    s_stop_smp = g_adxl.samples;
    for (int i = 0; i < 4; i++) {
        s_stop_pk[i] = g_mpu[i].c_pkts;
    }
    g_app.rec_m = 0;
    g_app.rec_a = 0;
    g_app.rec_state = RS_CLOSE;
}

static uint16_t sat16(uint32_t v) { return (v > 0xFFFFu) ? 0xFFFFu : (uint16_t)v; }

static void close_recording(void)
{
    g_app.rec_m = 0;
    g_app.rec_a = 0;
    pump_all(true);

    lf_end_t e;
    memset(&e, 0, sizeof e);
    e.reason = s_end_reason;
    /* Кадры, принятые в очереди, все записаны (pump_all выше), если не было ошибки карты */
    e.m_written = g_app.qm.put_ok;
    e.a_written = g_app.qa.put_ok;
    e.m_dropped = g_app.qm.dropped;
    e.a_dropped = g_app.qa.dropped;
    for (int i = 0; i < 4; i++) {
        e.fifo_resets[i] = g_mpu[i].c_fiforst;
        e.empty_ticks[i] = g_mpu[i].c_empty;
        e.dropped_pkts[i] = g_mpu[i].c_dropped;
        e.bus_err[i] = sat16(g_mpu[i].c_buserr);
        e.mpu_fail[i] = g_mpu[i].fault;
    }
    e.adxl_overrun = g_adxl.overrun;
    e.spi_err = sat16(g_adxl.spi_err);
    e.adxl_fail = g_adxl.fault;
    e.ticks_missed = g_app.ticks_missed;
    e.tick_slips = tb_tick_slips();
    e.cycle_overruns = mpu_acq_overruns();
    e.adxl_samples = s_stop_smp - s_t0_smp;
    e.adxl_wdt_kicks = g_adxl.wdt_kicks;
    e.sd_write_max_ms = sat16(s_sd_max_ms);
    e.qm_peak = sat16(g_app.qm.peak);
    e.qa_peak = sat16(g_app.qa.peak);
    e.t_start_us = s_t0_us;
    e.t_stop_us = s_stop_us;
    e.uart_dropped = dbg_tx_dropped();

    uint8_t eb[LF_END_BYTES];
    (void)lf_put_end(eb, &e);
    bool ok = true;
    bool had_error = s_sd_error;
    if (s_file_open) {
        s_sd_error = false;
        ok = file_write(eb, LF_END_BYTES);
#if HAVE_F_EXPAND
        if (FILE_PREALLOC_BYTES) {
            (void)f_truncate(&s_file);
        }
#endif
        ok = file_sync() && ok;
        ok = (f_close(&s_file) == FR_OK) && ok;
        s_file_open = false;
    }
    dbg_set_blocking(true);                               /* запись кончилась: вывод снова без потерь */
    const char *tail = SD_ENABLE ? (ok ? "записан" : "НЕ записан") : "не пишется (SD_ENABLE=0)";
    dbg_printf("КОНЕЦ: причина=%u, кадров M=%lu A=%lu, потеряно в очередях M=%lu A=%lu%s\r\n", (unsigned)s_end_reason,
               (unsigned long)e.m_written, (unsigned long)e.a_written, (unsigned long)e.m_dropped,
               (unsigned long)e.a_dropped, had_error ? " (была ошибка карты: часть кадров не записана)" : "");
    dbg_printf("  байт=%lu, итоговый блок: %s, самая долгая операция с картой %lu мс, пик очередей M %lu/%lu A %lu/%lu Б\r\n",
               (unsigned long)s_bytes_written, tail, (unsigned long)s_sd_max_ms, (unsigned long)g_app.qm.peak,
               (unsigned long)(g_app.qm.size - 1u), (unsigned long)g_app.qa.peak, (unsigned long)(g_app.qa.size - 1u));
    for (int i = 0; i < 4; i++) {
        dbg_printf("  MPU%d: пакетов=%lu пустых тиков=%lu отброшено=%lu сбросов=%lu |q|≠1=%lu ошибок шины=%lu отказ=%u\r\n", i,
                   (unsigned long)g_mpu[i].c_pkts, (unsigned long)e.empty_ticks[i], (unsigned long)e.dropped_pkts[i],
                   (unsigned long)e.fifo_resets[i], (unsigned long)g_mpu[i].c_badq, (unsigned long)g_mpu[i].c_buserr,
                   (unsigned)e.mpu_fail[i]);
    }
    diag_flush(0);
    diag_print_stats();
    dbg_printf("  ADXL: отсчётов=%lu overrun=%lu spi_err=%lu сторож=%lu ISR_max=%lu мкс\r\n", (unsigned long)e.adxl_samples,
               (unsigned long)e.adxl_overrun, (unsigned long)g_adxl.spi_err, (unsigned long)g_adxl.wdt_kicks,
               (unsigned long)g_adxl.isr_us_max);
    dbg_printf("  Тики: пропущено=%lu, TIM2-пересинхр.=%lu, циклов опроса прервано=%lu, самый долгий цикл=%lu мкс\r\n",
               (unsigned long)g_app.ticks_missed, (unsigned long)tb_tick_slips(), (unsigned long)e.cycle_overruns,
               (unsigned long)g_app.tick_isr_us_max);
    if (e.uart_dropped) {
        dbg_printf("  Консоль: потеряно символов при выводе во время записи: %lu (на данные не влияет)\r\n",
                   (unsigned long)e.uart_dropped);
    }
    s_err_latched = (s_end_reason != 0u) || !ok;
}

/* ------------------------------------------------------------------ тесты m / a */

/* Q30 → строка ±d.dddd (без printf("%f": float в newlib-nano не включён) */
static void fmt_q(char *dst, size_t n, int32_t q)
{
    int64_t v = ((int64_t)q * 10000) / (int64_t)(1 << 30);
    char sign = (v < 0) ? '-' : '+';
    uint32_t a = (uint32_t)((v < 0) ? -v : v);
    snprintf(dst, n, "%c%lu.%04lu", sign, (unsigned long)(a / 10000u), (unsigned long)(a % 10000u));
}

static uint8_t snap_read(mpu_sample_t out[4])
{
    uint32_t s1, s2;
    uint8_t m;
    do {
        s1 = g_app.snap_seq;
        __DMB();
        memcpy(out, g_app.snap, 4u * sizeof(mpu_sample_t));
        m = g_app.snap_mask;
        __DMB();
        s2 = g_app.snap_seq;
    } while ((s1 & 1u) || s1 != s2);
    return m;
}

/* Раз в секунду в тесте m: кватернионы (w x y z). Частоты печатает строка состояния. */
static void test_print_quats(void)
{
    mpu_sample_t sn[4];
    uint8_t mask = snap_read(sn);
    s_test.sec++;
    for (int i = 0; i < 4; i++) {
        if (mask & (1u << i)) {
            char b[4][12];
            for (int j = 0; j < 4; j++) {
                fmt_q(b[j], sizeof b[j], sn[i].q[j]);
            }
            dbg_printf("  [%us] MPU%d q: %s %s %s %s\r\n", (unsigned)s_test.sec, i, b[0], b[1], b[2], b[3]);
        } else {
            dbg_printf("  [%us] MPU%d: нет данных\r\n", (unsigned)s_test.sec, i);
        }
    }
}

/* Итог за всё окно теста. Печатается после close_recording() */
static void test_print_summary(void)
{
    uint32_t dus = s_stop_us - s_t0_us;
    if (dus == 0u) dus = 1u;
    dbg_printf("=== Итог теста %s: длительность %lu.%03lu с, файл %s ===\r\n",
               (s_test.mode == REC_MPU) ? "MPU" : "ADXL", (unsigned long)(dus / 1000000u),
               (unsigned long)((dus / 1000u) % 1000u), s_name);
    if (s_test.mode == REC_MPU) {
        for (int i = 0; i < 4; i++) {
            uint64_t x10 = ((uint64_t)s_stop_pk[i] * 10000000u + dus / 2u) / dus;     /* Гц ×10 */
            dbg_printf("  MPU%d: пакетов=%lu → %lu.%lu Гц (номинал %u)\r\n", i, (unsigned long)s_stop_pk[i],
                       (unsigned long)(x10 / 10u), (unsigned long)(x10 % 10u), (unsigned)DMP_RATE_HZ);
        }
    } else {
        uint32_t ds = s_stop_smp - s_t0_smp;
        uint32_t hz = (uint32_t)(((uint64_t)ds * 1000000u + dus / 2u) / dus);
        dbg_printf("  ADXL: отсчётов=%lu → частота %lu Гц (номинал %u)\r\n", (unsigned long)ds, (unsigned long)hz,
                   (unsigned)ADXL_ODR_HZ);
        dbg_printf("  (точность около ±%u Гц: FIFO читается пачками по %u отсчётов; генератор ADXL345 имеет свой допуск)\r\n",
                   (unsigned)((uint64_t)ADXL_WATERMARK * 1000000u / dus + 1u), (unsigned)ADXL_WATERMARK);
    }
}

static void test_begin(uint8_t mode)
{
    bool is_m = (mode == REC_MPU);
    dbg_printf("Тест %s 10 с: проверка подключения…\r\n", is_m ? "MPU" : "ADXL");
    (void)app_check_sd();                                 /* карту проверяем до запуска опроса: монтирование долгое */
    bool ok = g_app.sd_ok && (is_m ? app_start_mpu(true) : app_start_adxl(true));
    if (!ok) {
        dbg_printf("Тест отменён: %s\r\n", !g_app.sd_ok ? "нет карты SD"
                                               : (is_m ? "MPU не прошли проверку" : "ADXL345 не прошёл проверку"));
        app_idle();
        app_update_state();
        s_err_latched = true;
        return;
    }
    if (!is_m) {
        app_ticks_start();                                /* тики без опроса MPU: сторож ADXL */
    }
    s_err_latched = false;
    memset(&s_test, 0, sizeof s_test);
    s_test.mode = mode;
    g_app.snap_mask = 0;
    if (!start_recording(mode)) {
        app_idle();
        return;
    }
    s_test.active = true;
    uint32_t now = HAL_GetTick();
    s_test.t_end_ms = now + TEST_DURATION_MS;
    s_test.next_ms = now + TEST_PRINT_MS;
    dbg_printf(is_m ? "Идёт тест: запись на карту только MPU, кватернионы и состояние раз в секунду. B1 — досрочный стоп\r\n"
                    : "Идёт тест: запись на карту только ADXL, состояние раз в секунду. B1 — досрочный стоп\r\n");
}

/* ------------------------------------------------------------------ служебное */
void rec_init(void)
{
    s_err_latched = false;
    s_mark_toggle = 0;
#if BATT_CHECK_ENABLE
    HAL_ADCEx_Calibration_Start(&hadc1);
#endif
}

void print_status(void)
{
    static const char *nm[] = { "FAULT", "READY", "RECORD", "CLOSE" };
    dbg_printf("Состояние: %s; SYSCLK=%lu Гц (%s); тиков=%lu пропущено=%lu slip=%lu цикл_max=%luмкс прервано=%lu\r\n",
               nm[g_app.rec_state], (unsigned long)SystemCoreClock, clock_source_name(), (unsigned long)g_app.ticks_done,
               (unsigned long)g_app.ticks_missed, (unsigned long)tb_tick_slips(), (unsigned long)g_app.tick_isr_us_max,
               (unsigned long)mpu_acq_overruns());
    dbg_printf("MPU: DMP %u Гц, акселерометр ±%u g, гироскоп ±%u °/с, ФНЧ %u Гц\r\n", (unsigned)DMP_RATE_HZ,
               (unsigned)MPU_ACCEL_FSR_G, (unsigned)MPU_GYRO_FSR_DPS, (unsigned)MPU_LPF_HZ);
    for (int i = 0; i < 4; i++) {
        mpu_dev_t *d = &g_mpu[i];
        dbg_printf(" MPU%d %s state=%u fault=%u pkts=%lu empty=%lu drop=%lu rst=%lu part=%lu |q|=%lu bus=%lu\r\n", i,
                   mpu_type_name(d->type), d->state, d->fault, (unsigned long)d->c_pkts, (unsigned long)d->c_empty,
                   (unsigned long)d->c_dropped, (unsigned long)d->c_fiforst, (unsigned long)d->c_partial,
                   (unsigned long)d->c_badq, (unsigned long)d->c_buserr);
    }
    for (int b = 1; b <= 2; b++) {
        i2c_bus_t *ib = i2cb_get((uint8_t)b);
        dbg_printf(" I2C%d: ошибок=%lu восстановлений=%lu, DMA обменов=%lu (самый долгий %lu мкс)\r\n", b,
                   (unsigned long)ib->errors, (unsigned long)ib->recoveries, (unsigned long)ib->dma_ok,
                   (unsigned long)ib->dma_us_max);
        dbg_printf("       BERR=%lu ARLO=%lu AF=%lu OVR=%lu TIMEOUT=%lu BUSY=%lu DMA-таймаут=%lu, ложных BERR пропущено=%lu\r\n",
                   (unsigned long)ib->err_cnt[0], (unsigned long)ib->err_cnt[1], (unsigned long)ib->err_cnt[2],
                   (unsigned long)ib->err_cnt[3], (unsigned long)ib->err_cnt[4], (unsigned long)ib->err_cnt[5],
                   (unsigned long)ib->err_cnt[6], (unsigned long)ib->berr_ignored);
    }
    dbg_printf(" ADXL present=%u fault=%u irq=%lu samples=%lu overrun=%lu spi_err=%lu сторож=%lu isr_max=%luмкс\r\n",
               g_adxl.present, g_adxl.fault, (unsigned long)g_adxl.irq_count, (unsigned long)g_adxl.samples,
               (unsigned long)g_adxl.overrun, (unsigned long)g_adxl.spi_err, (unsigned long)g_adxl.wdt_kicks,
               (unsigned long)g_adxl.isr_us_max);
    diag_print_stats();
    dbg_printf(" Очереди: M used=%lu пик=%lu drop=%lu, A used=%lu пик=%lu drop=%lu; консоль потеряла %lu Б; батарея=%lu мВ\r\n",
               (unsigned long)spsc_used(&g_app.qm), (unsigned long)g_app.qm.peak, (unsigned long)g_app.qm.dropped,
               (unsigned long)spsc_used(&g_app.qa), (unsigned long)g_app.qa.peak, (unsigned long)g_app.qa.dropped,
               (unsigned long)dbg_tx_dropped(), (unsigned long)batt_mv());
}

static void help(void)
{
    dbg_printf("Команды: m — читать MPU 10 с, a — читать ADXL 10 с, B1 — запись обоих (старт/стоп)\r\n");
    dbg_printf("         s — статус, r — повторная идентификация, x — тест SD, h — помощь\r\n");
    dbg_printf("         t YYMMDDHHMMSS — установить время (для имён файлов)\r\n");
}

static void handle_uart(void)
{
    static char line[24];
    static uint8_t n;
    uint8_t c;
    if (g_app.rec_state == RS_RECORD || g_app.rec_state == RS_CLOSE) {
        return;                                          /* во время записи UART не опрашивается */
    }
    while (dbg_getc(&c)) {
        if (c == '\r' || c == '\n') {
            if (n == 0u) continue;
            line[n] = 0;
            n = 0;
            switch (line[0]) {
            case 'h': help(); break;
            case 's': print_status(); break;
            case 'm': test_begin(REC_MPU); break;
            case 'a': test_begin(REC_ADXL); break;
            case 'x': selftest_sd(); break;
            case 'r': app_bringup(); break;
            case 't':
                dbg_printf(set_time_from_text(&line[2]) ? "Время установлено\r\n" : "Формат: t YYMMDDHHMMSS\r\n");
                break;
            default: help(); break;
            }
            if (g_app.rec_state == RS_RECORD) {
                return;                                  /* начался тест: остаток строки не разбираем */
            }
        } else if (n < sizeof line - 1u) {
            line[n++] = (char)c;
        }
    }
}

static bool button_event(bool raw, bool *prev, uint32_t *t_change)
{
    uint32_t now = HAL_GetTick();
    bool pressed_edge = false;
    if (raw != *prev && (uint32_t)(now - *t_change) >= 30u) {      /* антидребезг 30 мс */
        *t_change = now;
        *prev = raw;
        pressed_edge = raw;
    }
    return pressed_edge;
}

static void update_leds(uint32_t now)
{
    switch (g_app.rec_state) {
    case RS_FAULT:      led_red(true);  led_green(false); break;
    case RS_READY:      led_red(s_err_latched); led_green(!s_err_latched); break;
    case RS_RECORD:     led_red(false); led_green((now / 500u) & 1u); break;   /* 1 Гц */
    default:            led_red(false); led_green(true); break;
    }
}

void rec_task(void)
{
    static bool prev_start, prev_mark;
    static uint32_t t_start, t_mark;

    handle_uart();                                       /* может занять время (проверка датчиков в тесте) */
    diag_flush(2);                                       /* события отказов MPU и ошибок I2C — в консоль */
    uint32_t now = HAL_GetTick();
    update_leds(now);

    bool ev_start = button_event(btn_start_raw(), &prev_start, &t_start);
    bool ev_mark = button_event(btn_mark_raw(), &prev_mark, &t_mark);

    if (ev_mark && g_app.rec_state == RS_RECORD && g_app.rec_m) {
        s_mark_toggle ^= 1u;
        g_app.pending_event = s_mark_toggle ? LF_EV_START : LF_EV_STOP;     /* начало / конец прохода */
    }

    switch (g_app.rec_state) {
    case RS_FAULT:
        if (ev_start) dbg_printf("Ошибка инициализации: команда 'r' после исправления\r\n");
        break;

    case RS_READY:
        if (ev_start) {
            s_err_latched = false;
            /* опрос запускается только сейчас; повторные старты быстрые (DMP уже загружен).
             * ADXL — первым: его настройка занимает ~10 мс, а у MPU после сброса FIFO уже идут пакеты. */
            if (app_start_adxl(false) && app_start_mpu(false)) {
                if (!start_recording(REC_BOTH)) {
                    app_idle();
                }
            } else {
                dbg_printf("Не удалось запустить датчики; 'r' — повторная идентификация\r\n");
                app_idle();
                app_update_state();
                s_err_latched = true;
            }
        }
        break;

    case RS_RECORD:
        /* Стоп — первым делом, до любых обращений к карте: данные после нажатия не записываются */
        if (ev_start || (s_test.active && (int32_t)(now - s_test.t_end_ms) >= 0)) {
            begin_close();
            break;
        }
        pump_all(false);
        if ((uint32_t)(now - s_t_sync_ms) >= SYNC_PERIOD_MS) {
            s_t_sync_ms = now;
            pump_all(true);                                  /* ФТ-2.5: сброс неполных блоков и f_sync раз в секунду */
            if (!s_sd_error && !file_sync()) {
                s_sd_error = true;
                s_end_reason = 1;
            }
            uint32_t mv = batt_mv();
            if (BATT_CHECK_ENABLE && mv != 0u && mv < BATT_LOW_MV) {
                s_end_reason = 3;
                begin_close();
                break;
            }
        }
        if (s_sd_error) {
            begin_close();
            break;
        }
        if ((int32_t)(now - s_st.next_ms) >= 0) {
            status_print();
        }
        if (s_test.active && s_test.mode == REC_MPU && (int32_t)(now - s_test.next_ms) >= 0) {
            s_test.next_ms += TEST_PRINT_MS;
            test_print_quats();
        }
        break;

    case RS_CLOSE:
        close_recording();
        if (s_test.active) {
            test_print_summary();
            s_test.active = false;
        }
        app_idle();                                          /* чтение остановлено: датчики снова не опрашиваются */
        app_update_state();
        break;
    }
}
