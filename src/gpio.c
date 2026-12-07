/**
 * @file gpio.c
 * @brief Реализация функций инициализации GPIO для STM32F4xx.
 */

#include "gpio.h"

/**
 * @brief Включает тактирование указанного порта GPIO на шине AHB1.
 *
 * @param[in] port Указатель на структуру порта GPIO.
 * @retval true  Тактирование успешно включено.
 * @retval false Передан неподдерживаемый или некорректный указатель на порт.
 */
static bool GPIO_EnableClock(GPIO_TypeDef *port) {
    if      (port == GPIOA) RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    else if (port == GPIOB) RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    else if (port == GPIOC) RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
    else if (port == GPIOD) RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN;
    else if (port == GPIOE) RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN;
    else if (port == GPIOH) RCC->AHB1ENR |= RCC_AHB1ENR_GPIOHEN;
    else return false;

    /** 
     * @note Согласно Errata STM32F4, после включения тактирования периферии на шине AHB
     * требуется задержка в 2 такта шины перед обращением к её регистрам.
     * Фиктивное чтение регистра гарантирует завершение операции записи.
     */
    volatile uint32_t dummy = RCC->AHB1ENR;
    (void)dummy;
    return true;
}

bool GPIO_PinInit(const GPIO_PinInit_t *cfg) {
    /* Валидация входных параметров */
    if (cfg == NULL || cfg->port == NULL || cfg->pin > 15U || cfg->af > 15U) {
        return false;
    }

    if (!GPIO_EnableClock(cfg->port)) {
        return false;
    }

    const uint8_t pin = cfg->pin;
    /* Смещение для 2-битных полей в регистрах MODER, OSPEEDR и PUPDR */
    const uint32_t pos2 = pin * 2U;

    /* Настройка режима работы вывода (MODER) */
    cfg->port->MODER &= ~(3U << pos2);
    cfg->port->MODER |=  ((uint32_t)cfg->mode << pos2);

    /* Тип выхода и скорость актуальны только для режимов выхода и альтернативной функции */
    if (cfg->mode == GPIO_MODE_OUTPUT || cfg->mode == GPIO_MODE_AF) {
        cfg->port->OTYPER &= ~(1U << pin);
        cfg->port->OTYPER |=  ((uint32_t)cfg->otype << pin);

        cfg->port->OSPEEDR &= ~(3U << pos2);
        cfg->port->OSPEEDR |=  ((uint32_t)cfg->speed << pos2);
    }

    /* Настройка подтягивающих резисторов (PUPDR) */
    cfg->port->PUPDR &= ~(3U << pos2);
    cfg->port->PUPDR |=  ((uint32_t)cfg->pupd << pos2);

    /* Настройка мультиплексора альтернативной функции (AFR) */
    if (cfg->mode == GPIO_MODE_AF) {
        /* AFR[0] (AFRL) отвечает за пины 0..7, AFR[1] (AFRH) — за пины 8..15 */
        uint8_t afr_idx   = pin >> 3U;          /* Эквивалентно pin / 8 */
        uint8_t afr_shift = (pin & 0x07U) * 4U; /* Эквивалентно (pin % 8) * 4 бита на пин */

        cfg->port->AFR[afr_idx] &= ~(0x0FU << afr_shift);
        cfg->port->AFR[afr_idx] |=  ((uint32_t)cfg->af << afr_shift);
    }

    return true;
}