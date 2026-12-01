#include "stm32f4xx.h"
#include "clock.h"

void SystemClock_Config(void) {

    // Включаем HSI 16 МГц
    RCC->CR |= RCC_CR_HSION;
    while (!(RCC->CR & RCC_CR_HSIRDY)) {}

    // Регулятор питания Scale 2 (до 84 МГц)
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    PWR->CR &= ~PWR_CR_VOS;
    PWR->CR |= PWR_CR_VOS_1;

    // Flash: 2 цикла ожидания + кэши инструкций и данных
    FLASH->ACR = FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_PRFTEN | FLASH_ACR_LATENCY_2WS;
    while ((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_2WS) {}

    // Делители шин: AHB = 84 МГц (/1), APB1 = 42 МГц (/2), APB2 = 84 МГц (/1)
    RCC->CFGR &= ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2);
    RCC->CFGR |= RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_PPRE2_DIV1;

    // Настройка PLL (16 МГц / 16 * 336 / 4 = 84 МГц)
    RCC->CR &= ~RCC_CR_PLLON;
    while (RCC->CR & RCC_CR_PLLRDY) {}

    RCC->PLLCFGR = (16U << RCC_PLLCFGR_PLLM_Pos) |
                   (336U << RCC_PLLCFGR_PLLN_Pos) |
                   (1U << RCC_PLLCFGR_PLLP_Pos)  |
                   (7U << RCC_PLLCFGR_PLLQ_Pos)  |
                   RCC_PLLCFGR_PLLSRC_HSI;

    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY)) {}

    // Переключаем SYSCLK на PLL
    RCC->CFGR &= ~RCC_CFGR_SW;
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {}

    // Обновляем SystemCoreClock (84000000)
    SystemCoreClockUpdate();
}

// Включение тактирования шин
void PeriphClock_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C2EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
}