#ifndef CLOCK_H
#define CLOCK_H

#include <stdint.h>

/**
 * @brief  Настраивает системное тактирование ядра и периферийных шин.
 * @note   Использует внутренний RC-генератор HSI (16 МГц) и умножитель PLL.
 *         Итоговые частоты: SYSCLK = 84 МГц, AHB = 84 МГц, APB1 = 42 МГц, APB2 = 84 МГц.
 *         Автоматически настраивает регулятор питания (Scale 2) и задержки Flash (2 WS).
 */
void SystemClock_Config(void);

/**
 * @brief  Включает тактирование используемой периферии на шинах AHB1 и APB1.
 * @note   Активирует модули DMA1, I2C1, TIM2.
 */
void PeriphClock_Init(void);

/**
 * @brief  Обновляет и возвращает текущую тактовую частоту ядра (SYSCLK).
 * @return Частота системной шины в Гц.
 */
uint32_t Clock_GetSysFreqHz(void);

/**
 * @brief  Вычисляет текущую тактовую частоту периферийной шины APB1.
 * @note   Учитывает аппаратный предделитель PPRE1 из регистра RCC->CFGR.
 * @return Частота шины APB1 в Гц.
 */
uint32_t Clock_GetAPB1FreqHz(void);

#endif