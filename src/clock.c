#include "stm32f4xx.h"
#include "clock.h"

void SystemClock_Config(void) {

    // Включаем внутренний генератор HSI 16 МГц и ждем стабилизации
    RCC->CR |= RCC_CR_HSION;
    while (!(RCC->CR & RCC_CR_HSIRDY)) {}

    // Настраиваем регулятор питания на Scale 2 (оптимально для частот до 84 МГц)
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    PWR->CR &= ~PWR_CR_VOS;
    PWR->CR |= PWR_CR_VOS_1;

    // Настраиваем Flash: 2 цикла ожидания (Latency) для 84 МГц + кэши и предвыборка
    FLASH->ACR = FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_PRFTEN | FLASH_ACR_LATENCY_2WS;
    while ((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_2WS) {}

    // Устанавливаем делители шин: AHB = 84 МГц (/1), APB1 = 42 МГц (/2), APB2 = 84 МГц (/1)
    RCC->CFGR &= ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2);
    RCC->CFGR |= RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_PPRE2_DIV1;

    // Отключаем PLL перед реконфигурацией
    RCC->CR &= ~RCC_CR_PLLON;
    while (RCC->CR & RCC_CR_PLLRDY) {}

    // Конфигурируем PLL: VCO_in = 16 МГц / 16 = 1 МГц; VCO_out = 1 * 336 = 336 МГц; SYSCLK = 336 / 4 = 84 МГц
    RCC->PLLCFGR = (16U << RCC_PLLCFGR_PLLM_Pos) |
                   (336U << RCC_PLLCFGR_PLLN_Pos) |
                   (1U << RCC_PLLCFGR_PLLP_Pos)  | // Битовое значение 1 соответствует делителю /4
                   (7U << RCC_PLLCFGR_PLLQ_Pos)  | // Для USB/SDIO: 336 / 7 = 48 МГц
                   RCC_PLLCFGR_PLLSRC_HSI;

    // Запускаем PLL и ждем захвата частоты
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY)) {}

    // Переключаем источник системного тактирования на PLL
    RCC->CFGR &= ~RCC_CFGR_SW;
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {}

    // Синхронизируем глобальную переменную CMSIS SystemCoreClock
    SystemCoreClockUpdate();
}

uint32_t Clock_GetSysFreqHz(void) {
    SystemCoreClockUpdate();
    return SystemCoreClock;
}

uint32_t Clock_GetAPB1FreqHz(void) {
    uint32_t sys_clk = Clock_GetSysFreqHz();
    
    // Биты PPRE1: 0xx = /1; 100 (4) = /2; 101 (5) = /4; 110 (6) = /8; 111 (7) = /16
    uint32_t ppre1 = (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
    uint32_t apb1_clk = sys_clk;

    if (ppre1 >= 4U) {
        apb1_clk = sys_clk >> (ppre1 - 3U);
    }
    return apb1_clk;
}

void PeriphClock_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
}