#include "hw.h"
#include "app_config.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

void hw_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};

    /* CS: сначала уровень 1, потом режим «выход» (ADXL345: CS = 1 с момента включения) */
    HAL_GPIO_WritePin(ADXL_CS_PORT, ADXL_CS_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(SD_CS_PORT, SD_CS_PIN, GPIO_PIN_SET);
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Pin = ADXL_CS_PIN;  HAL_GPIO_Init(ADXL_CS_PORT, &g);
    g.Pin = SD_CS_PIN;    HAL_GPIO_Init(SD_CS_PORT, &g);

    /* светодиоды */
    HAL_GPIO_WritePin(LED_G_PORT, LED_G_PIN | LED_R_PIN, GPIO_PIN_RESET);
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin = LED_G_PIN | LED_R_PIN;
    HAL_GPIO_Init(LED_G_PORT, &g);

    /* кнопки */
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    g.Pin = BTN_MARK_PIN;   HAL_GPIO_Init(BTN_MARK_PORT, &g);
    g.Pull = GPIO_NOPULL;   /* B1 на Nucleo имеет внешнюю подтяжку */
    g.Pin = BTN_START_PIN;  HAL_GPIO_Init(BTN_START_PORT, &g);

    /* DWT: счётчик тактов для delay_us() */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    /* Блокирующие вызовы HAL внутри программного прерывания ждут SysTick: он обязан быть приоритетнее всех */
    HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);

    dbg_init();
}

void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000u);
    while ((uint32_t)(DWT->CYCCNT - start) < ticks) {
    }
}

void led_green(bool on) { HAL_GPIO_WritePin(LED_G_PORT, LED_G_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET); }
void led_red(bool on)   { HAL_GPIO_WritePin(LED_R_PORT, LED_R_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET); }
bool btn_start_raw(void) { return HAL_GPIO_ReadPin(BTN_START_PORT, BTN_START_PIN) == GPIO_PIN_RESET; }
bool btn_mark_raw(void)  { return HAL_GPIO_ReadPin(BTN_MARK_PORT, BTN_MARK_PIN) == GPIO_PIN_RESET; }

/* ------------------------------------------------------------------ отладочный вывод */
_Static_assert((DBG_TX_BUF & (DBG_TX_BUF - 1u)) == 0u, "DBG_TX_BUF: степень двойки (индексы по модулю)");
static uint8_t s_tx[DBG_TX_BUF];
static volatile uint32_t s_tx_head, s_tx_tail;       /* head пишет главный цикл, tail — прерывание USART2 */
static volatile uint32_t s_tx_dropped;
static volatile bool s_tx_blocking = true;

void dbg_init(void)
{
    huart2.Init.BaudRate = DBG_UART_BAUD;              /* не зависит от того, что выставлено в CubeMX */
    (void)HAL_UART_Init(&huart2);
    HAL_NVIC_SetPriority(USART2_IRQn, IRQ_PRIO_UART, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
}

void dbg_set_blocking(bool on) { s_tx_blocking = on; }
bool dbg_is_blocking(void)     { return s_tx_blocking; }
uint32_t dbg_tx_dropped(void)  { return s_tx_dropped; }

uint32_t dbg_tx_free(void)
{
    uint32_t used = (s_tx_head - s_tx_tail) % DBG_TX_BUF;
    return DBG_TX_BUF - 1u - used;
}

static void tx_kick(void)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();                                   /* CR1 меняет и прерывание (гасит TXEIE) */
    USART2->CR1 |= USART_CR1_TXEIE;
    __set_PRIMASK(pm);
}

static void tx_put(const char *p, uint32_t n)
{
    uint32_t t0 = HAL_GetTick();
    bool can_wait = (__get_IPSR() == 0u) && (__get_PRIMASK() == 0u);   /* ждать можно только в главном цикле */
    uint32_t limit = s_tx_blocking ? 200u : DBG_REC_WAIT_MS;
    for (uint32_t i = 0; i < n; i++) {
        while (dbg_tx_free() == 0u) {
            if (!can_wait || (uint32_t)(HAL_GetTick() - t0) > limit) {
                s_tx_dropped += n - i;
                tx_kick();
                return;
            }
            tx_kick();
        }
        s_tx[s_tx_head] = (uint8_t)p[i];
        __DMB();
        s_tx_head = (s_tx_head + 1u) % DBG_TX_BUF;
    }
    tx_kick();
}

void dbg_printf(const char *fmt, ...)
{
    char buf[256];                                      /* кириллица в UTF-8 — 2 байта на символ */
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n > 0) {
        if (n > (int)sizeof buf - 1) {
            n = (int)sizeof buf - 1;
            /* не обрывать посередине символа UTF-8 (было «�» в консоли) */
            while (n > 0 && ((uint8_t)buf[n] & 0xC0u) == 0x80u) {
                n--;
            }
        }
        tx_put(buf, (uint32_t)n);
    }
}

void dbg_wait_idle(uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    while ((s_tx_head != s_tx_tail || !(USART2->SR & USART_SR_TC)) && (uint32_t)(HAL_GetTick() - t0) < timeout_ms) {
    }
}

bool dbg_getc(uint8_t *c)
{
    uint32_t sr = USART2->SR;
    if (sr & (USART_SR_RXNE | USART_SR_ORE)) {          /* чтение SR, затем DR сбрасывает и ORE */
        uint8_t v = (uint8_t)USART2->DR;
        if (sr & USART_SR_RXNE) {
            *c = v;
            return true;
        }
    }
    return false;
}

/* ТРЕБОВАНИЕ: в CubeMX не включать «USART2 global interrupt» — обработчик определён здесь */
void USART2_IRQHandler(void)
{
    if ((USART2->CR1 & USART_CR1_TXEIE) && (USART2->SR & USART_SR_TXE)) {
        if (s_tx_tail != s_tx_head) {
            USART2->DR = s_tx[s_tx_tail];
            s_tx_tail = (s_tx_tail + 1u) % DBG_TX_BUF;
        } else {
            USART2->CR1 &= ~USART_CR1_TXEIE;
        }
    }
}

/* Наименьший делитель, при котором fSPI ≤ max_hz. Возвращает константу SPI_BAUDRATEPRESCALER_x. */
uint32_t spi_pick_prescaler(uint32_t pclk_hz, uint32_t max_hz, uint32_t *actual_hz)
{
    static const uint32_t presc[8] = {
        SPI_BAUDRATEPRESCALER_2,   SPI_BAUDRATEPRESCALER_4,   SPI_BAUDRATEPRESCALER_8,
        SPI_BAUDRATEPRESCALER_16,  SPI_BAUDRATEPRESCALER_32,  SPI_BAUDRATEPRESCALER_64,
        SPI_BAUDRATEPRESCALER_128, SPI_BAUDRATEPRESCALER_256
    };
    uint32_t div = 2;
    for (int i = 0; i < 8; i++, div <<= 1) {
        if (pclk_hz / div <= max_hz) {
            if (actual_hz) {
                *actual_hz = pclk_hz / div;
            }
            return presc[i];
        }
    }
    if (actual_hz) {
        *actual_hz = pclk_hz / 256u;
    }
    return SPI_BAUDRATEPRESCALER_256;
}
