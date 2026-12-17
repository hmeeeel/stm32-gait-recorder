#include "adxl345.h"
#include "app_config.h"
#include "hw.h"
#include "timebase.h"
#include "logfmt.h"
#include <string.h>

/* Регистры (ADXL345 Rev. G, Register Map) */
#define R_DEVID        0x00u
#define R_OFSX         0x1Eu
#define R_BW_RATE      0x2Cu
#define R_POWER_CTL    0x2Du
#define R_INT_ENABLE   0x2Eu
#define R_INT_MAP      0x2Fu
#define R_INT_SOURCE   0x30u
#define R_DATA_FORMAT  0x31u
#define R_DATAX0       0x32u
#define R_FIFO_CTL     0x38u
#define R_FIFO_STATUS  0x39u
#define CMD_READ       0x80u
#define CMD_MB         0x40u

#define SPI_SPIN_LIMIT 40000u

adxl_t g_adxl;
static adxl_sink_t s_sink;
static volatile bool s_spi_fail;
static uint8_t s_frame[LF_FRAME_A_MAX];
static uint8_t s_samples[6u * ADXL_MAX_ENTRIES];

static inline void cs_low(void)  { ADXL_CS_PORT->BSRR = (uint32_t)ADXL_CS_PIN << 16; }
static inline void cs_high(void) { ADXL_CS_PORT->BSRR = ADXL_CS_PIN; }

/* Обмен байтом через регистры SPI1: быстрее и детерминированнее HAL (ISR читает до 33 отсчётов) */
static uint8_t spi1_xfer(uint8_t v)
{
    uint32_t n = SPI_SPIN_LIMIT;
    while (!(SPI1->SR & SPI_SR_TXE)) {
        if (--n == 0u) { s_spi_fail = true; return 0xFFu; }
    }
    SPI1->DR = v;
    n = SPI_SPIN_LIMIT;
    while (!(SPI1->SR & SPI_SR_RXNE)) {
        if (--n == 0u) { s_spi_fail = true; return 0xFFu; }
    }
    return (uint8_t)SPI1->DR;
}

static uint8_t rd1(uint8_t reg)
{
    cs_low();
    (void)spi1_xfer(CMD_READ | reg);
    uint8_t v = spi1_xfer(0);
    cs_high();
    return v;
}

static void wr1(uint8_t reg, uint8_t val)
{
    cs_low();
    (void)spi1_xfer(reg);
    (void)spi1_xfer(val);
    cs_high();
}

/* Многобайтовое чтение: бит MB (0x40) обязателен для FIFO (ADXL, «Retrieving Data from FIFO») */
static void rd6(uint8_t *dst)
{
    cs_low();
    (void)spi1_xfer(CMD_READ | CMD_MB | R_DATAX0);          /* 0xF2 */
    for (int i = 0; i < 6; i++) {
        dst[i] = spi1_xfer(0);
    }
    cs_high();
}

void adxl_bind(const adxl_sink_t *s)
{
    s_sink = *s;
}

void adxl_reset_counters(void)
{
    g_adxl.overrun = 0;
    g_adxl.spi_err = 0;
    g_adxl.empty_irq = 0;
    g_adxl.seq = 0;
    g_adxl.wdt_kicks = 0;
    g_adxl.samples = 0;
    g_adxl.isr_us_max = 0;
}

void adxl_stop(void)
{
    g_adxl.running = false;
    HAL_NVIC_DisableIRQ(EXTI1_IRQn);
}

void adxl_watchdog(uint32_t now)
{
    if (!g_adxl.running) {
        return;
    }
    if (HAL_GPIO_ReadPin(ADXL_INT_PORT, ADXL_INT_PIN) == GPIO_PIN_SET &&
        (uint32_t)(now - g_adxl.last_isr_us) > ADXL_WDT_US) {
        g_adxl.wdt_kicks++;
        g_adxl.last_isr_us = now;                /* не дёргать повторно, пока обработчик не отработал */
        EXTI->SWIER = ADXL_INT_PIN;              /* программный запрос: ставит бит PR → EXTI1_IRQHandler */
    }
}

static bool spi1_configure(void)
{
    uint32_t actual = 0;
    uint32_t presc = spi_pick_prescaler(HAL_RCC_GetPCLK2Freq(), ADXL_SPI_MAX_HZ, &actual);
    g_adxl.spi_hz = actual;

    hspi1.Instance = SPI1;
    hspi1.Init.Mode = SPI_MODE_MASTER;
    hspi1.Init.Direction = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;             /* ADXL, стр. 14: CPOL = 1 */
    hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;                  /*                CPHA = 1 */
    hspi1.Init.NSS = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = presc;
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial = 10;
    if (HAL_SPI_Init(&hspi1) != HAL_OK) {
        return false;
    }
    __HAL_SPI_ENABLE(&hspi1);
    /* ≥ 2 МГц обязательно для 3200 Гц (ADXL, стр. 14) */
    return actual >= ADXL_SPI_MIN_HZ && actual <= ADXL_SPI_MAX_HZ;
}

bool adxl_init(void)
{
    memset(&g_adxl, 0, sizeof g_adxl);
    s_spi_fail = false;
    cs_high();                                   /* CS = 1 с момента включения */

    if (!spi1_configure()) {
        g_adxl.fault = 3;
        return false;
    }
    HAL_Delay(5);                                /* turn-on: ≤ 1,4 мс (ADXL, табл. 1, сноска 7) */

    g_adxl.devid = rd1(R_DEVID);
    if (g_adxl.devid != 0xE5u || s_spi_fail) {
        g_adxl.fault = s_spi_fail ? 3u : 1u;
        return false;
    }

    /* Настройка в режиме standby, затем включение измерения */
    wr1(R_POWER_CTL, 0x00);
    wr1(R_INT_ENABLE, 0x00);
    wr1(R_BW_RATE, ADXL_BW_RATE);                /* 0x0F: 3200 Гц, LOW_POWER = 0 */
    wr1(R_DATA_FORMAT, ADXL_DATA_FORMAT);        /* 0x0B */
    wr1(R_OFSX + 0, 0);
    wr1(R_OFSX + 1, 0);
    wr1(R_OFSX + 2, 0);
    wr1(R_INT_MAP, 0x00); // Когда в FIFO набралось 16 отсчётов, ADXL345 поднимает линию INT1
    /* Сброс FIFO переходом через bypass. Запись Samples = 0 мгновенно ставит бит watermark, поэтому
     * INT_ENABLE на этот момент выключен (ADXL, регистр FIFO_CTL). */
    wr1(R_FIFO_CTL, 0x00);
    wr1(R_FIFO_CTL, ADXL_FIFO_CTL);              /* 0x90: stream, watermark 16 */
    (void)rd1(R_INT_SOURCE);
    wr1(R_POWER_CTL, 0x08);                      /* Measure */
    HAL_Delay(3);                                /*  + 1,1 мс = 1,4 мс при 3200 Гц */

    g_adxl.bw_rate = rd1(R_BW_RATE);
    g_adxl.data_format = rd1(R_DATA_FORMAT);
    g_adxl.fifo_ctl = rd1(R_FIFO_CTL);
    if (g_adxl.bw_rate != ADXL_BW_RATE || (g_adxl.data_format & 0x0Fu) != (ADXL_DATA_FORMAT & 0x0Fu) ||
        g_adxl.fifo_ctl != ADXL_FIFO_CTL || s_spi_fail) {
        g_adxl.fault = s_spi_fail ? 3u : 2u;
        return false;
    }

    /* Прерывание: вывод PB1 — вход по фронту нарастания (INT1 активен высоким, INT_INVERT = 0) */
    GPIO_InitTypeDef g = {0};
    g.Pin = ADXL_INT_PIN;
    g.Mode = GPIO_MODE_IT_RISING;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(ADXL_INT_PORT, &g);
    __HAL_GPIO_EXTI_CLEAR_IT(ADXL_INT_PIN);
    HAL_NVIC_SetPriority(EXTI1_IRQn, IRQ_PRIO_ADXL, 0);
    HAL_NVIC_ClearPendingIRQ(EXTI1_IRQn);
    HAL_NVIC_EnableIRQ(EXTI1_IRQn);

    wr1(R_INT_ENABLE, ADXL_INT_ENABLE);          /* 0x02: watermark */
    g_adxl.int_enable = rd1(R_INT_ENABLE);
    g_adxl.present = (g_adxl.int_enable == ADXL_INT_ENABLE) && !s_spi_fail;
    g_adxl.last_isr_us = now_us();
    g_adxl.running = g_adxl.present;
    if (!g_adxl.present) {
        g_adxl.fault = s_spi_fail ? 3u : 2u;
    }
    return g_adxl.present;
}

void adxl_isr(void)
{
    uint32_t c0 = DWT->CYCCNT;
    uint8_t iter = 0;

    g_adxl.irq_count++;
    g_adxl.last_isr_us = now_us();
    do {
        uint32_t t_irq = now_us();
        uint8_t flags = 0;

        uint8_t src = rd1(R_INT_SOURCE);
        uint8_t entries = (uint8_t)(rd1(R_FIFO_STATUS) & 0x3Fu);   //FIFO_STATUS[5:0]: 0-33
        if (src & 0x01u) {                                       // Overrun: FIFO заполнен
            flags |= LF_FLAG_OVERRUN;
            g_adxl.overrun++;
        }
        uint8_t n = entries;
        if (n > ADXL_MAX_ENTRIES) {    //больше 33 — аппаратно невозможно: ошибка обмена
            flags |= LF_FLAG_SPIERR;
            g_adxl.spi_err++;
            n = 0;
        }
        if (n == 0u) {
            flags |= LF_FLAG_EMPTY;
            g_adxl.empty_irq++;
        }
        for (uint8_t k = 0; k < n; k++) {
            rd6(&s_samples[6u * k]);
            delay_us(ADXL_CS_GAP_US);  // 5 мкс между чтениями FIFO и до FIFO_STATUS
        }
        if (s_spi_fail) {
            s_spi_fail = false;
            flags |= LF_FLAG_SPIERR;
            g_adxl.spi_err++;
        }
        g_adxl.samples += n;

        if (s_sink.rec_active && *s_sink.rec_active && s_sink.qa) {
            lf_frame_a_t f = { g_adxl.seq, t_irq, n, flags, s_samples };
            g_adxl.seq++;   // seq растёт и для отброшенных кадров: потери видны по разрыву
            size_t len = lf_put_frame_a(s_frame, &f);
            (void)spsc_put(s_sink.qa, s_frame, (uint32_t)len);
        }
        iter++;
     // Если за время чтения накопилось ещё ≥ watermark, линия INT осталась высокой и нового фронта не будет
    } while (HAL_GPIO_ReadPin(ADXL_INT_PORT, ADXL_INT_PIN) == GPIO_PIN_SET && iter < 3u);

    uint32_t us = (uint32_t)(DWT->CYCCNT - c0) / (SystemCoreClock / 1000000u);
    if (us > g_adxl.isr_us_max) {
        g_adxl.isr_us_max = us;
    }
}

//Когда в FIFO набралось 16 отсчётов, ADXL345 поднимает линию INT1
void EXTI1_IRQHandler(void)
{
    if (__HAL_GPIO_EXTI_GET_IT(ADXL_INT_PIN) != 0x00u) {
        __HAL_GPIO_EXTI_CLEAR_IT(ADXL_INT_PIN);
        adxl_isr();
    }
}
