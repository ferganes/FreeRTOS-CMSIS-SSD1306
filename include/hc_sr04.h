#ifndef HC_SR04_H
#define HC_SR04_H

#include "stm32f4xx.h"
#include <stdint.h>
#include <stdbool.h>

/**
 * @brief Специальное значение длительности импульса при выходе за пределы диапазона
 *        или при зависании линии Echo в высоком уровне.
 */
#define HC_SR04_EVENT_OUT_OF_RANGE  UINT32_MAX

/**
 * @brief Выбор аппаратного канала таймера, к которому подключен выход Echo датчика.
 * @note  Драйвер использует режим PWM Input (захват двумя каналами одновременно),
 *        поэтому поддерживаются только 1-й и 2-й каналы таймера (входы TI1 / TI2).
 */
typedef enum {
    HC_SR04_TIM_CH1,    ///< Вход Echo подключен к каналу 1 таймера (TI1)
    HC_SR04_TIM_CH2     ///< Вход Echo подключен к каналу 2 таймера (TI2)
} HC_SR04_TimChannel_t;

/**
 * @brief Аппаратная конфигурация экземпляра датчика HC-SR04.
 * @note  Пины GPIO должны быть предварительно настроены на уровне платы (BSP):
 *        Trig -> Output Push-Pull, Echo -> Alternate Function (TIMx).
 */
typedef struct {
    uint32_t tim_clk_hz;                ///< Тактовая частота шины таймера в Гц (для расчета предделителя на 1 МГц)
    HC_SR04_TimChannel_t echo_tim_ch;   ///< Канал таймера, на который заведен сигнал Echo (CH1 или CH2)
    TIM_TypeDef *tim;                   ///< Указатель на периферийный модуль таймера (TIM2, TIM3 и т.д.)    
    IRQn_Type irqn;                     ///< Номер вектора прерывания таймера в контроллере NVIC (например, TIM2_IRQn)
    
    GPIO_TypeDef *trig_port;            ///< Порт GPIO вывода Trig (например, GPIOA)
    uint16_t trig_pin_mask;             ///< Битовая маска вывода Trig (например, 1U << 0)
    GPIO_TypeDef *echo_port;            ///< Порт GPIO вывода Echo (например, GPIOA)
    uint16_t echo_pin_mask;             ///< Битовая маска вывода Echo (например, 1U << 1)
} HC_SR04_Config_t;

/**
 * @brief Дескриптор (экземпляр) ультразвукового датчика HC-SR04.
 */
typedef struct {
    HC_SR04_Config_t cfg;               ///< Сохраненная аппаратная конфигурация датчика
    volatile bool is_busy;              ///< Флаг активного измерения (true — ожидание импульса Echo)
    uint32_t last_measurement;          ///< Длительность последнего измеренного импульса Echo в мкс
} HC_SR04_t;

void HC_SR04_Init(HC_SR04_t *dev, const HC_SR04_Config_t *cfg);
void HC_SR04_Trigger(HC_SR04_t *dev);
void HC_SR04_IRQHandler(HC_SR04_t *dev);
void HC_SR04_MeasureCallback(HC_SR04_t *dev, uint32_t pulse_us);
void HC_SR04_Reset(HC_SR04_t *dev);

#endif
