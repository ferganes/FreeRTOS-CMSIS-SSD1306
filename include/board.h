/**
 * @file board.h
 * @brief Пакет поддержки платы (BSP): назначение выводов, макросы управления и инициализация периферии.
 */

#ifndef BOARD_H
#define BOARD_H

#include "gpio.h"
#include "hc_sr04.h"

/** @defgroup Board_Pins Назначение выводов (Pinout)
 * @{
 */
#define I2C_SCL_PORT        GPIOB   /**< Порт линии тактирования I2C1 (SCL) */
#define I2C_SDA_PORT        GPIOB   /**< Порт линии данных I2C1 (SDA) */
#define I2C_SCL_PIN         6U      /**< Номер вывода SCL (PB6) */
#define I2C_SDA_PIN         7U      /**< Номер вывода SDA (PB7) */

#define ONBOARD_LED_PORT    GPIOC   /**< Порт встроенного светодиода на плате */
#define ONBOARD_LED_PIN     13U     /**< Номер вывода встроенного светодиода (PC13, активный низкий уровень) */

#define ACTUATOR_PORT       GPIOB   /**< Порт управления исполнительным механизмом / индикатором задачи */
#define ACTUATOR_PIN        5U      /**< Номер вывода исполнительного механизма (PB5) */

#define HC_SR04_TRIG_PORT   GPIOA   /**< Порт сигнала запуска (Trig) ультразвукового датчика */
#define HC_SR04_ECHO_PORT   GPIOA   /**< Порт приема эхо-сигнала (Echo) ультразвукового датчика */
#define HC_SR04_TRIG_PIN    0U      /**< Номер вывода Trig (PA0) */
#define HC_SR04_ECHO_PIN    1U      /**< Номер вывода Echo (PA1, вход захвата TIM2_CH2) */
/** @} */

/**
 * @brief Глобальный экземпляр заднего ультразвукового датчика HC-SR04.
 */
extern HC_SR04_t front_lidar_sensor;

/**
 * @brief Включает исполнительный механизм (устанавливает высокий уровень на выводе).
 */
static inline void Board_Actuator_On(void) {
    GPIO_SetPin(ACTUATOR_PORT, ACTUATOR_PIN);
}

/**
 * @brief Выключает исполнительный механизм (устанавливает низкий уровень на выводе).
 */
static inline void Board_Actuator_Off(void) {
    GPIO_ResetPin(ACTUATOR_PORT, ACTUATOR_PIN);
}

/**
 * @brief Включает встроенный светодиод на плате.
 * @note Светодиод на PC13 управляется инверсной логикой (включается нулем).
 */
static inline void Board_Led_On(void) {
    GPIO_ResetPin(ONBOARD_LED_PORT, ONBOARD_LED_PIN);
}

/**
 * @brief Выключает встроенный светодиод на плате.
 * @note Светодиод на PC13 управляется инверсной логикой (выключается единицей).
 */
static inline void Board_Led_Off(void) {
    GPIO_SetPin(ONBOARD_LED_PORT, ONBOARD_LED_PIN);
}

/**
 * @brief Инициализирует все используемые выводы GPIO платы.
 */
void Board_Pins_Init(void);

/**
 * @brief Инициализирует периферийные модули и внешние устройства (I2C, дисплей, датчики).
 */
void Board_Peripheral_Init(void);

/**
 * @brief Выполняет программное восстановление шины I2C1 и повторную инициализацию дисплея SSD1306.
 *
 * Используется при зависании шины I2C или сбоях питания/связи с экраном.
 */
void Board_Display_And_I2Cx_Recover(void);

/**
 * @brief Обработчик прерывания таймера TIM2 (используется для захвата длительности импульса Echo).
 */
void TIM2_IRQHandler(void);

#endif /* BOARD_H */