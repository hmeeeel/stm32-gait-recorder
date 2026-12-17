#include "clock.h"
#include "app_config.h"
#include "stm32f1xx_hal.h"

static uint8_t s_src = CLK_SRC_FAIL;

/* Ядро — на HSI 8 МГц напрямую: только так HAL разрешает перенастроить PLL */
static int sysclk_to_hsi(void)
{
    RCC_ClkInitTypeDef c = {0};
    c.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    c.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
    c.AHBCLKDivider = RCC_SYSCLK_DIV1;
    c.APB1CLKDivider = RCC_HCLK_DIV1;
    c.APB2CLKDivider = RCC_HCLK_DIV1;
    return HAL_RCC_ClockConfig(&c, FLASH_LATENCY_2) == HAL_OK;
}

static int pll_start(int use_hse)
{
    RCC_OscInitTypeDef o = {0};
    o.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    o.PLL.PLLState = RCC_PLL_ON;
    if (use_hse) {
        o.HSEState = RCC_HSE_BYPASS;              /* Nucleo: внешний тактовый сигнал от ST-LINK, кварца нет */
        o.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
        o.PLL.PLLSource = RCC_PLLSOURCE_HSE;
        o.PLL.PLLMUL = RCC_PLL_MUL9;              /* 8 × 9 = 72 МГц */
    } else {
        o.HSEState = RCC_HSE_OFF;                 /* выключить HSE после неудачной попытки */
        o.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
        o.PLL.PLLMUL = RCC_PLL_MUL16;             /* 4 × 16 = 64 МГц */
    }
    if (HAL_RCC_OscConfig(&o) != HAL_OK) {
        return 0;
    }
    RCC_ClkInitTypeDef c = {0};
    c.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    c.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    c.AHBCLKDivider = RCC_SYSCLK_DIV1;
    c.APB1CLKDivider = RCC_HCLK_DIV2;             /* APB1 ≤ 36 МГц */
    c.APB2CLKDivider = RCC_HCLK_DIV1;
    return HAL_RCC_ClockConfig(&c, FLASH_LATENCY_2) == HAL_OK;   /* > 48 МГц: 2 такта ожидания Flash */
}

void clock_init_max(void)
{
    if (HAL_RCC_GetSysClockFreq() >= SYSCLK_MIN_OK_HZ) {
        /* CubeMX уже настроил максимальную частоту — ничего не меняем, только определяем источник */
        s_src = ((RCC->CFGR & RCC_CFGR_PLLSRC) != 0u) ? CLK_SRC_HSE : CLK_SRC_HSI;
    } else if (!sysclk_to_hsi()) {
        s_src = CLK_SRC_FAIL;
    } else if (CLOCK_TRY_HSE && pll_start(1)) {
        s_src = CLK_SRC_HSE;
    } else if (pll_start(0)) {
        s_src = CLK_SRC_HSI;
    } else {
        s_src = CLK_SRC_FAIL;                     /* осталось 8 МГц HSI: при старте будет предупреждение */
    }

    /* ADC ≤ 14 МГц: PCLK2 / 6 (72 → 12 МГц, 64 → 10,7 МГц). Источник часов RTC (LSE) не трогается. */
    RCC_PeriphCLKInitTypeDef p = {0};
    p.PeriphClockSelection = RCC_PERIPHCLK_ADC;
    p.AdcClockSelection = RCC_ADCPCLK2_DIV6;
    (void)HAL_RCCEx_PeriphCLKConfig(&p);
}

uint8_t clock_source(void)
{
    return s_src;
}

const char *clock_source_name(void)
{
    return (s_src == CLK_SRC_HSE) ? "HSE bypass (ST-LINK MCO)" : (s_src == CLK_SRC_HSI) ? "HSI (точность ±1…2,5 %)"
                                                                                       : "НЕ ПЕРЕКЛЮЧЕНО";
}
