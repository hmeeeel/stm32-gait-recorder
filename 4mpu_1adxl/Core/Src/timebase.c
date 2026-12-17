#include "timebase.h"
#include "app_config.h"
#include "stm32f1xx_hal.h"

static volatile uint32_t s_hi;           /* старшие 16 бит времени */
static volatile uint32_t s_tick_seq;
static volatile uint32_t s_tick_us;
static volatile uint32_t s_next_us;
static volatile uint32_t s_slips;

bool tb_init(void)
{
    __HAL_RCC_TIM2_CLK_ENABLE();

    uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
    uint32_t tclk = ((RCC->CFGR & RCC_CFGR_PPRE1) == RCC_CFGR_PPRE1_DIV1) ? pclk1 : pclk1 * 2u;
    if (tclk == 0u || (tclk % 1000000u) != 0u) {
        return false;
    }

    TIM2->CR1 = 0;
    TIM2->PSC = (uint16_t)(tclk / 1000000u - 1u);
    TIM2->ARR = 0xFFFFu;
    TIM2->CNT = 0;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0;
    s_hi = 0;
    TIM2->DIER = TIM_DIER_UIE;
    HAL_NVIC_SetPriority(TIM2_IRQn, IRQ_PRIO_TIM2, 0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
    HAL_NVIC_SetPriority(APP_SWI_IRQn, IRQ_PRIO_SWI, 0);
    HAL_NVIC_EnableIRQ(APP_SWI_IRQn);
    TIM2->CR1 = TIM_CR1_CEN;
    return true;
}

uint32_t now_us(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t hi = s_hi;
    uint32_t cnt = TIM2->CNT;
    uint32_t sr = TIM2->SR;
    __set_PRIMASK(primask);
    /* Переполнение произошло, а обработчик ещё не выполнялся: CNT уже мал, а s_hi старый */
    if ((sr & TIM_SR_UIF) && cnt < 0x8000u) {
        hi++;
    }
    return (hi << 16) | cnt;
}

void tb_ticks_start(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_tick_seq = 0;
    uint32_t now = (s_hi << 16) | TIM2->CNT;
    s_tick_us = now;
    s_next_us = now + TICK_US;
    TIM2->CCR1 = (uint16_t)s_next_us;
    TIM2->SR = (uint16_t)~TIM_SR_CC1IF;
    TIM2->DIER |= TIM_DIER_CC1IE;
    __set_PRIMASK(primask);
}

void tb_ticks_stop(void)
{
    TIM2->DIER &= (uint16_t)~TIM_DIER_CC1IE;
    NVIC_ClearPendingIRQ(APP_SWI_IRQn);
}

void tb_tick_snapshot(uint32_t *seq, uint32_t *time_us)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *seq = s_tick_seq;
    *time_us = s_tick_us;
    __set_PRIMASK(primask);
}

uint32_t tb_tick_slips(void)
{
    return s_slips;
}

void TIM2_IRQHandler(void)
{
    uint32_t sr = TIM2->SR;

    if (sr & TIM_SR_UIF) {
        TIM2->SR = (uint16_t)~TIM_SR_UIF;       /* регистр SR: сброс записью 0 */
        s_hi++;
    }
    if ((sr & TIM_SR_CC1IF) && (TIM2->DIER & TIM_DIER_CC1IE)) {
        TIM2->SR = (uint16_t)~TIM_SR_CC1IF;
        s_tick_seq++;
        s_tick_us = s_next_us;                   /* время тика = запланированный момент сравнения */
        s_next_us += TICK_US;
        TIM2->CCR1 = (uint16_t)s_next_us;
        /* Если следующий момент уже позади (обработчик задержан дольше тика) — пересинхронизация */
        int16_t ahead = (int16_t)((uint16_t)s_next_us - (uint16_t)TIM2->CNT);
        if (ahead <= 2) {
            s_slips++;
            s_next_us = ((s_hi << 16) | TIM2->CNT) + TICK_US;
            TIM2->CCR1 = (uint16_t)s_next_us;
        }
        NVIC_SetPendingIRQ(APP_SWI_IRQn);
    }
}
