#ifndef GPIO_H
#define GPIO_H

#include "stm32f4xx.h"
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef enum {
    GPIO_MODE_INPUT  = 0U,
    GPIO_MODE_OUTPUT = 1U,
    GPIO_MODE_AF     = 2U,
    GPIO_MODE_ANALOG = 3U
} GPIO_Mode_t;

typedef enum {
    GPIO_OTYPE_PP = 0U, // Push-Pull
    GPIO_OTYPE_OD = 1U  // Open-Drain
} GPIO_OType_t;

typedef enum {
    GPIO_SPEED_LOW       = 0U,
    GPIO_SPEED_MEDIUM    = 1U,
    GPIO_SPEED_HIGH      = 2U,
    GPIO_SPEED_VERY_HIGH = 3U
} GPIO_Speed_t;

typedef enum {
    GPIO_PUPD_NONE = 0U,
    GPIO_PUPD_UP   = 1U,
    GPIO_PUPD_DOWN = 2U
} GPIO_PuPd_t;

typedef struct {
    GPIO_TypeDef *port;
    uint8_t       pin;   // 0..15
    GPIO_Mode_t   mode;
    GPIO_OType_t  otype;
    GPIO_Speed_t  speed;
    GPIO_PuPd_t   pupd;
    uint8_t       af;    // 0..15 (используется только при GPIO_MODE_AF)
} GPIO_PinInit_t;

// Инициализация пина по переданной структуре конфигурации
bool GPIO_PinInit(const GPIO_PinInit_t *cfg);


// Включаем пин
static inline void GPIO_SetPin(GPIO_TypeDef *port, uint8_t pin) {
    port->BSRR = (1U << pin);
}
// Выключаем пин
static inline void GPIO_ResetPin(GPIO_TypeDef *port, uint8_t pin) {
    port->BSRR = (1U << (pin + 16U));
}

#endif
