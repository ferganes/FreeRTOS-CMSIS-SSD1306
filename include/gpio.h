/**
 * @file gpio.h
 * @brief Драйвер для базовой инициализации и управления выводами GPIO (STM32F4xx).
 */

#ifndef GPIO_H
#define GPIO_H

#include "stm32f4xx.h"
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/**
 * @brief Режимы работы вывода GPIO (регистр MODER).
 */
typedef enum {
    GPIO_MODE_INPUT  = 0U, /**< Режим цифрового входа */
    GPIO_MODE_OUTPUT = 1U, /**< Режим цифрового выхода общего назначения */
    GPIO_MODE_AF     = 2U, /**< Режим альтернативной функции (периферия) */
    GPIO_MODE_ANALOG = 3U  /**< Аналоговый режим (АЦП/ЦАП или отключение триггера Шмитта) */
} GPIO_Mode_t;

/**
 * @brief Тип выходного каскада GPIO (регистр OTYPER).
 */
typedef enum {
    GPIO_OTYPE_PP = 0U, /**< Двухтактный выход (Push-Pull) */
    GPIO_OTYPE_OD = 1U  /**< Открытый сток (Open-Drain) */
} GPIO_OType_t;

/**
 * @brief Скорость переключения фронтов вывода GPIO (регистр OSPEEDR).
 */
typedef enum {
    GPIO_SPEED_LOW       = 0U, /**< Низкая скорость */
    GPIO_SPEED_MEDIUM    = 1U, /**< Средняя скорость */
    GPIO_SPEED_HIGH      = 2U, /**< Высокая скорость */
    GPIO_SPEED_VERY_HIGH = 3U  /**< Очень высокая скорость */
} GPIO_Speed_t;

/**
 * @brief Конфигурация подтягивающих резисторов (регистр PUPDR).
 */
typedef enum {
    GPIO_PUPD_NONE = 0U, /**< Без подтяжки (Floating) */
    GPIO_PUPD_UP   = 1U, /**< Подтяжка к питанию (Pull-Up) */
    GPIO_PUPD_DOWN = 2U  /**< Подтяжка к земле (Pull-Down) */
} GPIO_PuPd_t;

/**
 * @brief Структура конфигурации вывода GPIO.
 */
typedef struct {
    GPIO_TypeDef *port;  /**< Указатель на периферийный порт (GPIOA..GPIOH) */
    uint8_t       pin;   /**< Номер вывода (допустимые значения: 0..15) */
    GPIO_Mode_t   mode;  /**< Режим работы вывода */
    GPIO_OType_t  otype; /**< Тип выхода (используется в режимах OUTPUT и AF) */
    GPIO_Speed_t  speed; /**< Скорость работы (используется в режимах OUTPUT и AF) */
    GPIO_PuPd_t   pupd;  /**< Конфигурация подтяжки */
    uint8_t       af;    /**< Номер альтернативной функции 0..15 (только для GPIO_MODE_AF) */
} GPIO_PinInit_t;

/**
 * @brief Инициализирует вывод GPIO согласно переданной структуре конфигурации.
 *
 * Автоматически включает тактирование соответствующего порта на шине AHB1
 * и настраивает регистры MODER, OTYPER, OSPEEDR, PUPDR и AFR.
 *
 * @param[in] cfg Указатель на структуру с параметрами инициализации.
 * @retval true  Инициализация прошла успешно.
 * @retval false Ошибка параметров (NULL-указатель, неверный порт, пин > 15 или AF > 15).
 */
bool GPIO_PinInit(const GPIO_PinInit_t *cfg);

/**
 * @brief Устанавливает высокий логический уровень (1) на указанном выводе.
 *
 * Использует атомарную запись в младшую половину регистра BSRR.
 *
 * @param[in,out] port Указатель на структуру порта GPIO (например, GPIOA).
 * @param[in]     pin  Номер вывода (0..15).
 */
static inline void GPIO_SetPin(GPIO_TypeDef *port, uint8_t pin) {
    port->BSRR = (1U << pin);
}

/**
 * @brief Устанавливает низкий логический уровень (0) на указанном выводе.
 *
 * Использует атомарную запись в старшую половину регистра BSRR (сдвиг на 16 бит).
 *
 * @param[in,out] port Указатель на структуру порта GPIO (например, GPIOA).
 * @param[in]     pin  Номер вывода (0..15).
 */
static inline void GPIO_ResetPin(GPIO_TypeDef *port, uint8_t pin) {
    port->BSRR = (1U << (pin + 16U));
}

#endif /* GPIO_H */