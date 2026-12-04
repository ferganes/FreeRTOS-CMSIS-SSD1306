#include "hc_sr04.h"
#include "gpio.h"

#include <stddef.h>

// Параметры конфигурации аппаратного таймера
#define TIM_TARGET_FREQ_HZ          1000000U    // Целевая частота счета: 1 МГц (1 тик = 1 мкс)
#define TIM_MAX_ARR                 UINT32_MAX  // Максимальный период автоперезагрузки счетчика
#define TIM_IC_FILTER_8_SAMPLES     3U          // Цифровой фильтр входа захвата ICxF = 0011 (8 тактов)
#define TIM_IRQ_PRIORITY            6U          // Приоритет прерывания NVIC (ниже порога FreeRTOS syscall)

// Паспортные константы датчика HC-SR04
#define HC_SR04_TRIG_PULSE_MCS      12U         // Длительность стартового импульса Trig (по даташиту >= 10 мкс)

/**
 * @brief Настройка таймера в режим PWM Input для захвата длительности импульса Echo.
 * @note  Один канал таймера настраивается на прямой вход (передний фронт),
 *        соседний канал — на перекрестный вход (задний фронт + генерация прерывания).
 */
static void TIM_Capture_Init(HC_SR04_t *dev) {

    TIM_TypeDef *tim = dev->cfg.tim;
  
    // Останавливаем таймер и настраиваем базовый счетчик (1 тик = 1 мкс)
    tim->CR1 &= ~TIM_CR1_CEN;
    tim->PSC = (dev->cfg.tim_clk_hz / TIM_TARGET_FREQ_HZ) - 1U;
    tim->ARR = TIM_MAX_ARR;
    tim->EGR = TIM_EGR_UG;
    tim->SR = 0;

    // Отключаем каналы захвата и сбрасываем полярность перед реконфигурацией
    tim->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC1P | TIM_CCER_CC1NP | TIM_CCER_CC2P | TIM_CCER_CC2NP);
    tim->CCMR1 &= ~(TIM_CCMR1_CC1S | TIM_CCMR1_IC1F | TIM_CCMR1_CC2S | TIM_CCMR1_IC2F);
    tim->SR = ~(TIM_SR_CC1IF | TIM_SR_CC2IF | TIM_SR_CC1OF | TIM_SR_CC2OF);

    if (dev->cfg.echo_tim_ch == HC_SR04_TIM_CH1) {
        // Вход TI1: Канал 1 — прямой (передний фронт), Канал 2 — перекрестный (задний фронт)
        tim->CCMR1 |= TIM_CCMR1_CC1S_0 | (TIM_IC_FILTER_8_SAMPLES << TIM_CCMR1_IC1F_Pos)

                   |  TIM_CCMR1_CC2S_1 | (TIM_IC_FILTER_8_SAMPLES << TIM_CCMR1_IC2F_Pos);

        tim->CCER |= TIM_CCER_CC2P | TIM_CCER_CC1E | TIM_CCER_CC2E;
        tim->DIER |= TIM_DIER_CC2IE;
    } else {
        // Вход TI2: Канал 2 — прямой (передний фронт), Канал 1 — перекрестный (задний фронт)
        tim->CCMR1 |= TIM_CCMR1_CC2S_0 | (TIM_IC_FILTER_8_SAMPLES << TIM_CCMR1_IC2F_Pos)

                   |  TIM_CCMR1_CC1S_1 | (TIM_IC_FILTER_8_SAMPLES << TIM_CCMR1_IC1F_Pos);

        tim->CCER |= TIM_CCER_CC1P | TIM_CCER_CC1E | TIM_CCER_CC2E;
        tim->DIER |= TIM_DIER_CC1IE;
    }

    // Настраиваем вектор прерывания в NVIC и запускаем счетчик
    NVIC_SetPriority(dev->cfg.irqn, TIM_IRQ_PRIORITY);
    NVIC_EnableIRQ(dev->cfg.irqn);

    tim->CR1 |= TIM_CR1_CEN;
}

/**
 * @brief Инициализация GPIO и таймера для конкретного экземпляра датчика HC-SR04.
 */
void HC_SR04_Init(HC_SR04_t *dev, const HC_SR04_Config_t *cfg) {

    if (dev == NULL || cfg == NULL) return;

    // Сохраняем конфигурацию и сбрасываем начальное состояние
    dev->cfg = *cfg;
    const HC_SR04_Config_t *c = &dev->cfg;    

    dev->is_busy = false; 
    dev->last_measurement = 0;
    
    // Настройка вывода Trig (цифровой выход Push-Pull)
    GPIO_PinInit_t trig_cfg = { 
        c->trig_port,
        c->trig_pin,
        GPIO_MODE_OUTPUT, 
        GPIO_OTYPE_PP, 
        GPIO_SPEED_VERY_HIGH, 
        GPIO_PUPD_NONE,
        0U
    };
    GPIO_PinInit(&trig_cfg);
    GPIO_ResetPin(c->trig_port, c->trig_pin);
 
    // Настройка вывода Echo (альтернативная функция таймера с подтяжкой к земле)
    GPIO_PinInit_t echo_cfg = {
        c->echo_port,
        c->echo_pin, 
        GPIO_MODE_AF, 
        GPIO_OTYPE_PP, 
        GPIO_SPEED_LOW, 
        GPIO_PUPD_DOWN, 
        c->echo_tim_af
    };
    GPIO_PinInit(&echo_cfg);

    // Инициализация аппаратного захвата таймера
    TIM_Capture_Init(dev);
}


void HC_SR04_Reset(HC_SR04_t *dev) {

    if (dev == NULL) return;

    const HC_SR04_Config_t *c = &dev->cfg;
    TIM_TypeDef *tim = c->tim;    

    NVIC_DisableIRQ(c->irqn);

    // Очищаем старые флаги захвата и помечаем датчик как свободный
    dev->is_busy = false;
    tim->SR = ~(TIM_SR_CC1IF | TIM_SR_CC2IF | TIM_SR_CC1OF | TIM_SR_CC2OF);    

    NVIC_EnableIRQ(c->irqn);
}


/**
 * @brief Формирование стартового импульса Trig (12 мкс) для запуска замера.
 */
void HC_SR04_Trigger(HC_SR04_t *dev) {

    if (dev == NULL || dev->is_busy) return;

    const HC_SR04_Config_t *c = &dev->cfg;
    TIM_TypeDef *tim = c->tim;

    // Если линия Echo зависла в '1', принудительно вызываем прерывание захвата для обработки ошибки
    if (c->echo_port->IDR & (1U << c->echo_pin)) {        
        if (c->echo_tim_ch == HC_SR04_TIM_CH1) {
            tim->EGR = TIM_EGR_CC2G;        
        } else {
            tim->EGR = TIM_EGR_CC1G;
        }
        return;
    }

    // Очищаем старые флаги захвата и помечаем датчик как занятый
    tim->SR = ~(TIM_SR_CC1IF | TIM_SR_CC2IF | TIM_SR_CC1OF | TIM_SR_CC2OF);
    dev->is_busy = true;

    // Формируем импульс длительностью 12 мкс по счетчику таймера
    GPIO_SetPin(c->trig_port, c->trig_pin);

    uint32_t start_us = tim->CNT;
    while ((tim->CNT - start_us) < HC_SR04_TRIG_PULSE_MCS) {}
    
    GPIO_ResetPin(c->trig_port, c->trig_pin);
}

/**
 * @brief Обработка прерывания по заднему фронту Echo и расчет длительности импульса.
 */
void HC_SR04_IRQHandler(HC_SR04_t *dev) {

    if (dev == NULL) return;

    const HC_SR04_Config_t *c = &dev->cfg;
    TIM_TypeDef *tim = c->tim;

    uint32_t rising_edge  = 0;
    uint32_t falling_edge = 0;
    bool captured = false;

    // Вычитываем метки времени переднего и заднего фронтов в зависимости от выбранного канала
    if (c->echo_tim_ch == HC_SR04_TIM_CH1) {
        if (tim->SR & TIM_SR_CC2IF) {
            rising_edge  = tim->CCR1;
            falling_edge = tim->CCR2; // Чтение CCR2 сбрасывает флаг CC2IF
            captured = true;
        }
    } else {
        if (tim->SR & TIM_SR_CC1IF) {
            rising_edge  = tim->CCR2;
            falling_edge = tim->CCR1; // Чтение CCR1 сбрасывает флаг CC1IF
            captured = true;
        }
    }

    if (captured) {
        // Если после захвата Echo всё ещё в '1' (программный триггер ошибки), фиксируем Out of range
        uint32_t pulse_mcs = (c->echo_port->IDR & (1U << c->echo_pin))
                            ? HC_SR04_EVENT_OUT_OF_RANGE
                            : (falling_edge - rising_edge);

        dev->last_measurement = pulse_mcs;
        dev->is_busy = false;

        HC_SR04_MeasureCallback(dev, pulse_mcs);
    }
}
