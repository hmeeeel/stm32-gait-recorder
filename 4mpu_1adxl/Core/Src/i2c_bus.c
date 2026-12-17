#include "i2c_bus.h"
#include "app_config.h"
#include "diag.h"

static i2c_bus_t s_bus[2];
static DMA_HandleTypeDef s_dma[4];          /* 0: I2C1_RX (ch7), 1: I2C1_TX (ch6), 2: I2C2_RX (ch5), 3: I2C2_TX (ch4) */
static void (*s_hook)(void);

static void dma_setup(DMA_HandleTypeDef *d, DMA_Channel_TypeDef *ch, uint32_t dir)
{
    d->Instance = ch;
    d->Init.Direction = dir;
    d->Init.PeriphInc = DMA_PINC_DISABLE;
    d->Init.MemInc = DMA_MINC_ENABLE;
    d->Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    d->Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    d->Init.Mode = DMA_NORMAL;
    d->Init.Priority = DMA_PRIORITY_HIGH;
    (void)HAL_DMA_Init(d);
}

void i2cb_init_buses(void)
{
    s_bus[0] = (i2c_bus_t){ .h = &hi2c1, .port = GPIOB, .scl_pin = GPIO_PIN_6, .sda_pin = GPIO_PIN_7, .id = 1,
                            .timeout_ms = I2C_TIMEOUT_MS, .dma_rx = &s_dma[0], .dma_tx = &s_dma[1],
                            .irq_ev = I2C1_EV_IRQn, .irq_er = I2C1_ER_IRQn, .irq_dma_rx = DMA1_Channel7_IRQn };
    s_bus[1] = (i2c_bus_t){ .h = &hi2c2, .port = GPIOB, .scl_pin = GPIO_PIN_10, .sda_pin = GPIO_PIN_11, .id = 2,
                            .timeout_ms = I2C_TIMEOUT_MS, .dma_rx = &s_dma[2], .dma_tx = &s_dma[3],
                            .irq_ev = I2C2_EV_IRQn, .irq_er = I2C2_ER_IRQn, .irq_dma_rx = DMA1_Channel5_IRQn };

    __HAL_RCC_DMA1_CLK_ENABLE();
    dma_setup(&s_dma[0], DMA1_Channel7, DMA_PERIPH_TO_MEMORY);
    dma_setup(&s_dma[1], DMA1_Channel6, DMA_MEMORY_TO_PERIPH);
    dma_setup(&s_dma[2], DMA1_Channel5, DMA_PERIPH_TO_MEMORY);
    dma_setup(&s_dma[3], DMA1_Channel4, DMA_MEMORY_TO_PERIPH);
    /* TX-каналы для передачи не используются, но HAL (I2C_ITError) обращается к hdmatx без проверки на NULL */
    __HAL_LINKDMA(&hi2c1, hdmarx, s_dma[0]);
    __HAL_LINKDMA(&hi2c1, hdmatx, s_dma[1]);
    __HAL_LINKDMA(&hi2c2, hdmarx, s_dma[2]);
    __HAL_LINKDMA(&hi2c2, hdmatx, s_dma[3]);

    for (int i = 0; i < 2; i++) {
        i2c_bus_t *b = &s_bus[i];
        HAL_NVIC_SetPriority(b->irq_ev, IRQ_PRIO_I2C, 0);
        HAL_NVIC_SetPriority(b->irq_er, IRQ_PRIO_I2C, 0);
        HAL_NVIC_SetPriority(b->irq_dma_rx, IRQ_PRIO_I2C, 0);
        HAL_NVIC_EnableIRQ(b->irq_ev);
        HAL_NVIC_EnableIRQ(b->irq_er);
        HAL_NVIC_EnableIRQ(b->irq_dma_rx);
    }
}

i2c_bus_t *i2cb_get(uint8_t bus_id)
{
    return (bus_id == 2u) ? &s_bus[1] : &s_bus[0];
}

void i2cb_set_async_hook(void (*hook)(void))
{
    s_hook = hook;
}

bool i2cb_recover(i2c_bus_t *b, bool force)
{
    uint32_t now = HAL_GetTick();

    if (!force) {
        if ((uint32_t)(now - b->rec_window_start) >= 1000u) {
            b->rec_window_start = now;
            b->rec_in_window = 0;
        }
        if (b->rec_in_window >= I2C_RECOVER_PER_SEC) {
            return false;                        /* лимит ФТ-1.7: не более 3 попыток в секунду на шину */
        }
        b->rec_in_window++;
    }
    b->recoveries++;

    HAL_I2C_DeInit(b->h);                        /* MspDeInit отдаёт выводы; дальше они наши */

    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    g.Pin = b->scl_pin;
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(b->port, &g);
    g.Pin = b->sda_pin;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(b->port, &g);

    HAL_GPIO_WritePin(b->port, b->scl_pin, GPIO_PIN_SET);
    delay_us(5);
    for (int i = 0; i < 9; i++) {                /* до 9 импульсов SCL, пока ведомый держит SDA */
        if (HAL_GPIO_ReadPin(b->port, b->sda_pin) == GPIO_PIN_SET) {
            break;
        }
        HAL_GPIO_WritePin(b->port, b->scl_pin, GPIO_PIN_RESET);
        delay_us(5);
        HAL_GPIO_WritePin(b->port, b->scl_pin, GPIO_PIN_SET);
        delay_us(5);
    }
    /* условие STOP: SDA 0→1 при SCL = 1 */
    g.Pin = b->sda_pin;
    g.Mode = GPIO_MODE_OUTPUT_OD;
    HAL_GPIO_Init(b->port, &g);
    HAL_GPIO_WritePin(b->port, b->sda_pin, GPIO_PIN_RESET);
    delay_us(5);
    HAL_GPIO_WritePin(b->port, b->scl_pin, GPIO_PIN_SET);
    delay_us(5);
    HAL_GPIO_WritePin(b->port, b->sda_pin, GPIO_PIN_SET);
    delay_us(5);

    HAL_GPIO_DeInit(b->port, b->scl_pin | b->sda_pin);
    /* HAL_I2C_Init на F1 делает SWRST: сбрасываются и биты DMAEN/LAST/ITEVTEN прерванного обмена */
    return HAL_I2C_Init(b->h) == HAL_OK;         /* MspInit вернёт альтернативную функцию выводов */
}

/* Блокирующий обмен не должен прерываться прерываниями с приоритетом ≥ 1 (ADXL345, тик TIM2).
 * Приём по опросу в HAL для STM32F1 содержит участки, критичные по времени (сброс ACK и установка STOP до конца
 * принимаемого байта). BASEPRI маскирует приоритеты 1…15 и оставляет приоритет 0: SysTick (таймауты HAL) и
 * прерывания I2C/DMA второй шины продолжают работать. Используется только при инициализации и сбросе FIFO. */
static inline uint32_t app_irq_mask(void)
{
    uint32_t old = __get_BASEPRI();
    __set_BASEPRI(1u << (8u - __NVIC_PRIO_BITS));
    return old;
}

static inline void app_irq_unmask(uint32_t old)
{
    __set_BASEPRI(old);
}

static void count_error(i2c_bus_t *b, HAL_StatusTypeDef st, uint32_t e)
{
    b->errors++;
    if (e & HAL_I2C_ERROR_BERR) b->err_cnt[0]++;
    if (e & HAL_I2C_ERROR_ARLO) b->err_cnt[1]++;
    if (e & HAL_I2C_ERROR_AF)   b->err_cnt[2]++;
    if (e & HAL_I2C_ERROR_OVR)  b->err_cnt[3]++;
    if ((e & HAL_I2C_ERROR_TIMEOUT) || st == HAL_TIMEOUT) b->err_cnt[4]++;
}

static bool pre_check(i2c_bus_t *b)
{
    /* После предыдущей транзакции флаг BUSY может держаться ещё несколько микросекунд, пока уходит STOP:
     * это не залипание шины. Ждём до 300 мкс и только потом считаем шину занятой. */
    uint32_t t0 = DWT->CYCCNT;
    uint32_t lim = 300u * (SystemCoreClock / 1000000u);
    while (__HAL_I2C_GET_FLAG(b->h, I2C_FLAG_BUSY) && (uint32_t)(DWT->CYCCNT - t0) < lim) {
    }
    if (__HAL_I2C_GET_FLAG(b->h, I2C_FLAG_BUSY)) {
        b->errors++;
        b->err_cnt[5]++;
        diag_i2c_snap_t sn;
        diag_i2c_snap(b, &sn);                           /* уровни SDA/SCL до восстановления */
        uint32_t rec0 = b->recoveries;
        (void)i2cb_recover(b, false);
        uint8_t rr = (b->recoveries == rec0) ? 0u : 1u;
        bool still = __HAL_I2C_GET_FLAG(b->h, I2C_FLAG_BUSY) != 0;
        diag_i2c_busy(b->id, &sn, rr, still);
        if (still) {
            return false;
        }
    }
    return true;
}

/* Отказ транзакции: снимок состояния шины ДО восстановления, затем восстановление и запись события.
 * snap == NULL — снять сейчас; иначе — снимок, сделанный раньше (в обработчике ошибки). */
static void fail_report(i2c_bus_t *b, uint8_t addr7, uint8_t reg, uint16_t n, bool wr, HAL_StatusTypeDef st, uint32_t c0,
                        const diag_i2c_snap_t *snap)
{
    uint32_t us = (uint32_t)(DWT->CYCCNT - c0) / (SystemCoreClock / 1000000u);
    diag_i2c_snap_t sn;
    if (snap) {
        sn = *snap;
    } else {
        diag_i2c_snap(b, &sn);
    }
    count_error(b, st, sn.err);
    uint32_t rec0 = b->recoveries;
    bool rok = i2cb_recover(b, false);
    uint8_t rr = (b->recoveries == rec0) ? 0u : (rok ? 1u : 2u);
    diag_i2c_error(b->id, addr7, reg, n, wr, (uint8_t)st, &sn, us, rr);
}

bool i2cb_read(i2c_bus_t *b, uint8_t addr7, uint8_t reg, uint8_t *dst, uint16_t n)
{
    if (b->async == I2CA_BUSY) {
        return false;                                    /* не должно случаться: автомат опроса это исключает */
    }
    if (!pre_check(b)) {
        return false;
    }
    uint32_t c0 = DWT->CYCCNT;
    uint32_t m = app_irq_mask();
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(b->h, (uint16_t)(addr7 << 1), reg, I2C_MEMADD_SIZE_8BIT,
                                            dst, n, b->timeout_ms);
    app_irq_unmask(m);
    if (st != HAL_OK) {
        fail_report(b, addr7, reg, n, false, st, c0, 0);
        return false;
    }
    return true;
}

bool i2cb_write(i2c_bus_t *b, uint8_t addr7, uint8_t reg, const uint8_t *src, uint16_t n)
{
    if (b->async == I2CA_BUSY) {
        return false;
    }
    if (!pre_check(b)) {
        return false;
    }
    uint32_t c0 = DWT->CYCCNT;
    uint32_t m = app_irq_mask();
    HAL_StatusTypeDef st = HAL_I2C_Mem_Write(b->h, (uint16_t)(addr7 << 1), reg, I2C_MEMADD_SIZE_8BIT,
                                             (uint8_t *)src, n, b->timeout_ms);
    app_irq_unmask(m);
    if (st != HAL_OK) {
        fail_report(b, addr7, reg, n, true, st, c0, 0);
        return false;
    }
    return true;
}

/* ------------------------------------------------------------------ асинхронный обмен (DMA) */

/* Ловушка HAL F1: при BERR HAL_I2C_ER_IRQHandler ставит SWRST, а он обнуляет CR2 (в том числе DMAEN).
 * I2C_ITError по сброшенному DMAEN решает, что DMA не было, и канал не останавливает: канал остаётся включённым,
 * хэндл — в BUSY, и каждый следующий HAL_DMA_Start_IT отказывает (err=DMA за единицы мкс) до перезагрузки.
 * Здесь канал приёма принудительно останавливается и хэндл возвращается в READY. Вызывать только когда
 * обмена на этой шине нет (async != I2CA_BUSY) или прерывания шины запрещены. */
static void dma_rx_release(i2c_bus_t *b)
{
    DMA_HandleTypeDef *d = b->h->hdmarx;
    if ((d->Instance->CCR & DMA_CCR_EN) == 0u && d->State == HAL_DMA_STATE_READY && d->Lock == HAL_UNLOCKED) {
        return;
    }
    __HAL_DMA_DISABLE_IT(d, DMA_IT_TC | DMA_IT_HT | DMA_IT_TE);
    __HAL_DMA_DISABLE(d);
    d->DmaBaseAddress->IFCR = (DMA_ISR_GIF1 << d->ChannelIndex);
    d->State = HAL_DMA_STATE_READY;
    __HAL_UNLOCK(d);
}

/* После BERR HAL оставляет SWRST = 1 (модуль I2C держится в сбросе), а i2cb_recover мог быть пропущен из-за
 * лимита 3/с. Без повторной инициализации шина так и останется нерабочей. HAL_I2C_Init сам снимает SWRST. */
static void periph_ensure_ready(i2c_bus_t *b)
{
    if ((b->h->Instance->CR1 & I2C_CR1_SWRST) != 0u || HAL_I2C_GetState(b->h) != HAL_I2C_STATE_READY) {
        (void)HAL_I2C_DeInit(b->h);
        (void)HAL_I2C_Init(b->h);
    }
}

bool i2cb_read_start(i2c_bus_t *b, uint8_t addr7, uint8_t reg, uint8_t *dst, uint16_t n)
{
    if (b->async != I2CA_IDLE || n < 2u) {
        return false;
    }
    dma_rx_release(b);                                   /* страховка: канал не должен остаться занятым */
    periph_ensure_ready(b);
    if (!pre_check(b)) {
        return false;
    }
    /* Время на шине: (адрес + регистр + адрес + n байт) × 9 бит. Таймаут — двойное время плюс запас. */
    uint32_t bus_us = ((uint32_t)(n + 3u) * 9u * 1000000u) / b->h->Init.ClockSpeed;
    b->a_limit = (2u * bus_us + I2C_DMA_MARGIN_US) * (SystemCoreClock / 1000000u);
    b->a_addr = addr7;
    b->a_reg = reg;
    b->a_n = n;
    b->a_t0 = DWT->CYCCNT;
    b->async = I2CA_BUSY;
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read_DMA(b->h, (uint16_t)(addr7 << 1), reg, I2C_MEMADD_SIZE_8BIT, dst, n);
    if (st != HAL_OK) {
        b->async = I2CA_IDLE;
        fail_report(b, addr7, reg, n, false, st, b->a_t0, 0);
        return false;
    }
    return true;
}

static void irqs_enable(i2c_bus_t *b, bool on)
{
    if (on) {
        HAL_NVIC_ClearPendingIRQ(b->irq_ev);
        HAL_NVIC_ClearPendingIRQ(b->irq_er);
        HAL_NVIC_ClearPendingIRQ(b->irq_dma_rx);
        HAL_NVIC_EnableIRQ(b->irq_ev);
        HAL_NVIC_EnableIRQ(b->irq_er);
        HAL_NVIC_EnableIRQ(b->irq_dma_rx);
    } else {
        HAL_NVIC_DisableIRQ(b->irq_ev);
        HAL_NVIC_DisableIRQ(b->irq_er);
        HAL_NVIC_DisableIRQ(b->irq_dma_rx);
    }
}

/* Прервать обмен, который не завершился: DMA стоп, шина — восстановление, событие в журнал */
static void abort_now(i2c_bus_t *b)
{
    irqs_enable(b, false);
    if (b->async == I2CA_DONE) {                 /* успел завершиться, пока мы решали */
        irqs_enable(b, true);
        return;
    }
    diag_i2c_snap_t sn;
    diag_i2c_snap(b, &sn);
    dma_rx_release(b);
    b->async = I2CA_IDLE;
    b->err_cnt[6]++;
    fail_report(b, b->a_addr, b->a_reg, b->a_n, false, HAL_TIMEOUT, b->a_t0, &sn);   /* recover делает SWRST */
    /* восстановление не выполнено (лимит 3/с): хотя бы сбросить периферию, иначе HAL останется в BUSY_RX */
    periph_ensure_ready(b);
    irqs_enable(b, true);
}

i2c_ares_t i2cb_async_result(i2c_bus_t *b)
{
    uint8_t s = b->async;
    if (s == I2CA_DONE) {
        uint32_t us = (uint32_t)(DWT->CYCCNT - b->a_t0) / (SystemCoreClock / 1000000u);
        if (us > b->dma_us_max) {
            b->dma_us_max = us;
        }
        b->dma_ok++;
        b->async = I2CA_IDLE;
        return A_OK;
    }
    if (s == I2CA_ERR) {
        diag_i2c_snap_t sn;
        diag_i2c_snap(b, &sn);
        sn.sr1 = b->cb_sr1;                      /* регистры на момент ошибки, а не после обработки HAL */
        sn.sr2 = b->cb_sr2;
        sn.err = b->cb_err;
        dma_rx_release(b);                       /* после BERR HAL канал не останавливает (см. dma_rx_release) */
        b->async = I2CA_IDLE;
        fail_report(b, b->a_addr, b->a_reg, b->a_n, false, HAL_ERROR, b->a_t0, &sn);
        periph_ensure_ready(b);                  /* если recover пропущен лимитом — снять SWRST */
        return A_FAIL;
    }
    if (s == I2CA_BUSY) {
        if ((uint32_t)(DWT->CYCCNT - b->a_t0) > b->a_limit) {
            abort_now(b);
            return (b->async == I2CA_DONE) ? i2cb_async_result(b) : A_FAIL;
        }
        return A_BUSY;
    }
    return A_FAIL;                               /* I2CA_IDLE: обмен не запускался */
}

void i2cb_async_abort(i2c_bus_t *b)
{
    if (b->async == I2CA_BUSY) {
        abort_now(b);
    }
    if (b->async == I2CA_DONE || b->async == I2CA_ERR) {
        b->async = I2CA_IDLE;                    /* результат никому не нужен: цикл опроса уже закрыт */
    }
}

/* ------------------------------------------------------------------ обратные вызовы HAL и прерывания */

static i2c_bus_t *bus_of(I2C_HandleTypeDef *h)
{
    return (h == &hi2c2) ? &s_bus[1] : &s_bus[0];
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *h)
{
    i2c_bus_t *b = bus_of(h);
    if (b->async == I2CA_BUSY) {
        b->async = I2CA_DONE;
        if (s_hook) {
            s_hook();
        }
    }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *h)
{
    i2c_bus_t *b = bus_of(h);
    if (b->async == I2CA_BUSY) {
        b->cb_sr1 = (uint16_t)h->Instance->SR1;
        b->cb_sr2 = (uint16_t)h->Instance->SR2;
        b->cb_err = (uint16_t)HAL_I2C_GetError(h);
        b->async = I2CA_ERR;
        if (s_hook) {
            s_hook();
        }
    }
}

void HAL_I2C_AbortCpltCallback(I2C_HandleTypeDef *h)
{
    HAL_I2C_ErrorCallback(h);
}

/* Errata STM32F10xx «Spurious bus error detection in master mode»: в режиме ведущего BERR может выставиться
 * по ошибке, при этом обмен на шине продолжается нормально; рекомендация ST — только сбросить флаг.
 * HAL на BERR делает SWRST и обрывает чтение: обрыв посреди пакета FIFO сдвигает указатель FIFO датчика
 * (дальше |q|≠1 и сброс FIFO). Поэтому одиночный BERR (без ARLO/AF/OVR/TIMEOUT) сбрасывается здесь, в HAL не идёт.
 * Если BERR был настоящим и обмен встал, его прервёт таймаут DMA (abort_now) с восстановлением шины.
 * SR2 не читается: чтение SR1 + SR2 сбросило бы ADDR, который ещё нужен обработчику событий HAL. */
static void er_irq(i2c_bus_t *b)
{
    uint32_t sr1 = b->h->Instance->SR1;
    const uint32_t other = I2C_SR1_ARLO | I2C_SR1_AF | I2C_SR1_OVR | I2C_SR1_PECERR | I2C_SR1_TIMEOUT |
                           I2C_SR1_SMBALERT;
    if ((sr1 & I2C_SR1_BERR) != 0u && (sr1 & other) == 0u) {     /* устройство всегда ведущее */
        __HAL_I2C_CLEAR_FLAG(b->h, I2C_FLAG_BERR);
        b->berr_ignored++;
        return;
    }
    HAL_I2C_ER_IRQHandler(b->h);
}

void I2C1_EV_IRQHandler(void)       { HAL_I2C_EV_IRQHandler(&hi2c1); }
void I2C1_ER_IRQHandler(void)       { er_irq(&s_bus[0]); }
void I2C2_EV_IRQHandler(void)       { HAL_I2C_EV_IRQHandler(&hi2c2); }
void I2C2_ER_IRQHandler(void)       { er_irq(&s_bus[1]); }
void DMA1_Channel7_IRQHandler(void) { HAL_DMA_IRQHandler(&s_dma[0]); }
void DMA1_Channel6_IRQHandler(void) { HAL_DMA_IRQHandler(&s_dma[1]); }
void DMA1_Channel5_IRQHandler(void) { HAL_DMA_IRQHandler(&s_dma[2]); }
void DMA1_Channel4_IRQHandler(void) { HAL_DMA_IRQHandler(&s_dma[3]); }
