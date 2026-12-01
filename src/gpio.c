#include "gpio.h"


static bool GPIO_EnableClock(GPIO_TypeDef *port) {
    if      (port == GPIOA) RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    else if (port == GPIOB) RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    else if (port == GPIOC) RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
    else if (port == GPIOD) RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN;
    else if (port == GPIOE) RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN;
    else if (port == GPIOH) RCC->AHB1ENR |= RCC_AHB1ENR_GPIOHEN;
    else return false;

    // Фиктивное чтение для задержки после включения тактирования
    volatile uint32_t dummy = RCC->AHB1ENR;
    (void)dummy;
    return true;
}

bool GPIO_PinInit(const GPIO_PinInit_t *cfg){
    
    if (cfg == NULL || cfg->port == NULL || cfg->pin > 15U || cfg->af > 15U) {
        return false;
    }

    if (!GPIO_EnableClock(cfg->port)) {
        return false;
    }

    const uint8_t pin = cfg->pin;
    const uint32_t pos2 = pin * 2U;

    // Режим работы
    cfg->port->MODER &= ~(3U << pos2);
    cfg->port->MODER |=  ((uint32_t)cfg->mode << pos2);

    // Тип выхода и скорость
    if (cfg->mode == GPIO_MODE_OUTPUT || cfg->mode == GPIO_MODE_AF) {
        cfg->port->OTYPER &= ~(1U << pin);
        cfg->port->OTYPER |=  ((uint32_t)cfg->otype << pin);

        cfg->port->OSPEEDR &= ~(3U << pos2);
        cfg->port->OSPEEDR |=  ((uint32_t)cfg->speed << pos2);
    }

    // Подтяжка (PUPDR)
    cfg->port->PUPDR &= ~(3U << pos2);
    cfg->port->PUPDR |=  ((uint32_t)cfg->pupd << pos2);

    // Альтернативная функция (AFR[0] для 0..7, AFR[1] для 8..15)
    if (cfg->mode == GPIO_MODE_AF) {
        uint8_t afr_idx   = pin >> 3U;          // pin / 8
        uint8_t afr_shift = (pin & 0x07U) * 4U; // (pin % 8) * 4

        cfg->port->AFR[afr_idx] &= ~(0x0FU << afr_shift);
        cfg->port->AFR[afr_idx] |=  ((uint32_t)cfg->af << afr_shift);
    }

    return true;
}
