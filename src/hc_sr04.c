#include "hc_sr04.h"
#include <stddef.h>

// Параметры конфигурации аппаратного таймера
#define TIM_TARGET_FREQ_HZ          1000000U    ///< Целевая частота счета: 1 МГц (1 тик = 1 мкс)
#define TIM_MAX_COUNTER             0xFFFFU     ///< Универсальный 16-битный период автоперезагрузки (65 535 мкс)
#define TIM_IC_FILTER_8_SAMPLES     3U          ///< Цифровой фильтр входа захвата ICxF = 0011 (8 тактов антидребезга)
#define TIM_IRQ_PRIORITY            6U          ///< Приоритет прерывания NVIC (ниже порога FreeRTOS configMAX_SYSCALL_INTERRUPT_PRIORITY)

// Паспортные константы датчика HC-SR04
#define HC_SR04_TRIG_PULSE_MCS      12U         ///< Длительность стартового импульса Trig в мкс (по даташиту >= 10 мкс)

/**
 * @brief  Настраивает базовый счетчик таймера на частоту 1 МГц (1 тик = 1 мкс).
 * @note   Если таймер уже запущен (например, другим датчиком на соседнем канале),
 *         повторная инициализация пропускается, чтобы не сбить текущий счет.
 * @param  tim        Указатель на регистры таймера.
 * @param  tim_clk_hz Входная тактовая частота шины таймера в Гц.
 */
static void TIM_Base_Init(TIM_TypeDef *tim, uint32_t tim_clk_hz) {

    // Защита для мульти-датчикового режима: не трогаем базу, если таймер уже тикает
    if ((tim->CR1 & TIM_CR1_CEN) != 0U) return;

    // Настраиваем предделитель на 1 МГц и потолок счета на 65535 (совместимо с 16- и 32-битными таймерами)
    tim->PSC = (tim_clk_hz / TIM_TARGET_FREQ_HZ) - 1U;
    tim->ARR = TIM_MAX_COUNTER;

    // Генерируем событие обновления (UG) для немедленной загрузки PSC из теневого регистра и сбрасываем флаги
    tim->EGR = TIM_EGR_UG;
    tim->SR = 0;
}

/**
 * @brief  Конфигурирует указанный канал таймера в режим Input Capture по обоим фронтам (Both Edges).
 * @note   Модифицирует только биты выбранного канала, не затрагивая остальные каналы таймера.
 * @param  tim Указатель на регистры таймера.
 * @param  ch  Индекс канала таймера (0..3 соответствует CH1..CH4).
 */
static void TIM_IC_ConfigChannel(TIM_TypeDef *tim, uint8_t ch) {

    if (ch > 3U) return;

    // Отключаем канал (CCxE) и сбрасываем полярность (CCxP, CCxNP) перед изменением CCMR.
    // В регистре CCER каждый канал занимает 4 бита, поэтому базовую маску 1-го канала сдвигаем на (ch * 4)
    tim->CCER &= ~((TIM_CCER_CC1E | TIM_CCER_CC1P | TIM_CCER_CC1NP) << (ch * 4U));

    // Сбрасываем старые флаги захвата (CCxIF) и переполнения (CCxOF) прямой записью '0'
    tim->SR = ~((TIM_SR_CC1IF | TIM_SR_CC1OF) << ch);

    // Выбираем регистр конфигурации: CCMR1 управляет CH1/CH2 (ch=0,1), CCMR2 — CH3/CH4 (ch=2,3)
    volatile uint32_t *ccmr;
    if (ch < 2U) {
        ccmr = &tim->CCMR1;
    } else {
        ccmr = &tim->CCMR2;
    }

    // Нечетные каналы (CH1, CH3 -> ch=0,2) лежат в младшем байте (сдвиг 0), четные (CH2, CH4 -> ch=1,3) — в старшем (сдвиг 8)
    uint32_t shift = (ch & 1U) * 8U;

    // Очищаем поля канала (направление CCxS, предделитель ICxPSC, фильтр ICxF) и задаем прямой вход + фильтр 8 тактов
    *ccmr &= ~((TIM_CCMR1_CC1S | TIM_CCMR1_IC1PSC | TIM_CCMR1_IC1F) << shift);
    *ccmr |= (TIM_CCMR1_CC1S_0 | (TIM_IC_FILTER_8_SAMPLES << TIM_CCMR1_IC1F_Pos)) << shift;

    // Включаем захват по обоим фронтам (CCxP=1, CCxNP=1 -> Both Edges) и активируем канал (CCxE=1)
    tim->CCER |= (TIM_CCER_CC1E | TIM_CCER_CC1P | TIM_CCER_CC1NP) << (ch * 4U);
}

/**
 * @brief  Разрешает прерывание захвата для выбранного канала и запускает счетчик таймера.
 * @param  tim  Указатель на регистры таймера.
 * @param  ch   Индекс канала таймера (0..3).
 * @param  irqn Вектор прерывания таймера в контроллере NVIC.
 */
static void TIM_IC_Start(TIM_TypeDef *tim, uint8_t ch, IRQn_Type irqn) {

    if (ch > 3U) return;

    // Разрешаем генерацию прерывания по захвату на выбранном канале (CC1IE..CC4IE)
    tim->DIER |= (TIM_DIER_CC1IE << ch);

    // Настраиваем приоритет в NVIC и разрешаем обработку прерывания ядром
    NVIC_SetPriority(irqn, TIM_IRQ_PRIORITY);
    NVIC_EnableIRQ(irqn);

    // Запускаем основной счетчик таймера
    tim->CR1 |= TIM_CR1_CEN;
}

/**
 * @brief  Проверяет флаг захвата канала и считывает захваченное значение счетчика.
 * @param  tim          Указатель на регистры таймера.
 * @param  ch           Индекс канала таймера (0..3).
 * @param  captured_val Указатель для записи считанного значения регистра CCRx.
 * @return true, если для данного канала был зафиксирован захват; false в противном случае.
 */
static bool TIM_IC_FetchCapture(TIM_TypeDef *tim, uint8_t ch, uint16_t *captured_val) {

    if (ch > 3U || captured_val == NULL) return false;

    // Проверяем, относится ли текущее прерывание к нашему каналу
    if ((tim->SR & (TIM_SR_CC1IF << ch)) == 0U) return false;

    // Читаем соответствующий регистр CCR1..CCR4 как элемент массива (чтение CCR также аппаратно сбрасывает CCxIF)
    *captured_val = (uint16_t)(&tim->CCR1)[ch];

    // Гарантированно сбрасываем флаг захвата и возможный флаг переполнения (CCxOF)
    tim->SR = ~((TIM_SR_CC1IF | TIM_SR_CC1OF) << ch);
    return true;
}

/**
 * @brief  Сбрасывает флаги захвата и переполнения для указанного канала в регистре статуса.
 * @param  tim Указатель на регистры таймера.
 * @param  ch  Индекс канала таймера (0..3).
 */
static void TIM_IC_ClearFlags(TIM_TypeDef *tim, uint8_t ch) {

    if (ch > 3U) return;
    tim->SR = ~((TIM_SR_CC1IF | TIM_SR_CC1OF) << ch);
}

/**
 * @brief  Программно инициирует событие захвата на канале для принудительного вызова IRQ.
 * @param  tim Указатель на регистры таймера.
 * @param  ch  Индекс канала таймера (0..3).
 */
static void TIM_IC_SoftwareCapture(TIM_TypeDef *tim, uint8_t ch) {

    if (ch > 3U) return;
    tim->EGR = (TIM_EGR_CC1G << ch);
}

/**
 * @brief  Возвращает текущее 16-битное значение счетчика таймера (CNT).
 * @param  tim Указатель на регистры таймера.
 * @return Текущее время в микросекундах (0..65535).
 */
static uint16_t TIM_GetCounter16(const TIM_TypeDef *tim) {
    return (uint16_t)tim->CNT;
}

void HC_SR04_Init(HC_SR04_t *dev, const HC_SR04_Config_t *cfg) {

    if (dev == NULL || cfg == NULL || cfg->tim == NULL ||
        cfg->trig_port == NULL || cfg->echo_port == NULL) {
        return;
    }

    // Сохраняем конфигурацию и сбрасываем внутреннее состояние конечного автомата
    dev->cfg = *cfg;
    const HC_SR04_Config_t *c = &dev->cfg;

    dev->is_busy = false;
    dev->last_measurement = 0;
    dev->rising_edge = 0;
    dev->waiting_falling = false;

    // Устанавливаем низкий логический уровень на линии Trig до запуска периферии
    c->trig_port->BSRR = (uint32_t)c->trig_pin_mask << 16U;

    // Инициализируем базовый таймер, канал захвата по обоим фронтам и прерывания
    TIM_Base_Init(c->tim, c->tim_clk_hz);
    TIM_IC_ConfigChannel(c->tim, (uint8_t)c->echo_tim_ch);
    TIM_IC_Start(c->tim, (uint8_t)c->echo_tim_ch, c->irqn);
}

void HC_SR04_Reset(HC_SR04_t *dev) {

    if (dev == NULL) return;

    const HC_SR04_Config_t *c = &dev->cfg;

    // Временно отключаем вектор прерывания для атомарного сброса состояния и флагов
    NVIC_DisableIRQ(c->irqn);

    dev->is_busy = false;
    dev->waiting_falling = false;
    TIM_IC_ClearFlags(c->tim, (uint8_t)c->echo_tim_ch);

    NVIC_EnableIRQ(c->irqn);
}

void HC_SR04_Trigger(HC_SR04_t *dev) {

    if (dev == NULL || dev->is_busy) return;

    const HC_SR04_Config_t *c = &dev->cfg;

    // Защита от зависания линии Echo в '1': переводим автомат сразу в фазу ожидания спада
    // и программно вызываем прерывание захвата для немедленной фиксации HC_SR04_EVENT_OUT_OF_RANGE
    if (c->echo_port->IDR & c->echo_pin_mask) {
        dev->is_busy = true;
        dev->waiting_falling = true;
        TIM_IC_SoftwareCapture(c->tim, (uint8_t)c->echo_tim_ch);
        return;
    }

    // Очищаем возможные паразитные флаги захвата и переводим датчик в режим ожидания переднего фронта
    TIM_IC_ClearFlags(c->tim, (uint8_t)c->echo_tim_ch);
    dev->is_busy = true;
    dev->waiting_falling = false;

    // Формируем стартовый импульс длительностью 12 мкс на линии Trig по аппаратному счетчику таймера
    c->trig_port->BSRR = c->trig_pin_mask;

    uint16_t start_us = TIM_GetCounter16(c->tim);
    while ((uint16_t)(TIM_GetCounter16(c->tim) - start_us) < HC_SR04_TRIG_PULSE_MCS) {}

    c->trig_port->BSRR = (uint32_t)c->trig_pin_mask << 16U;
}

void HC_SR04_IRQHandler(HC_SR04_t *dev) {

    if (dev == NULL) return;

    const HC_SR04_Config_t *c = &dev->cfg;
    uint16_t captured_val = 0;

    // Вычитываем метку времени, если прерывание вызвано именно нашим каналом таймера
    if (!TIM_IC_FetchCapture(c->tim, (uint8_t)c->echo_tim_ch, &captured_val)) {
        return;
    }

    if (!dev->waiting_falling) {
        // Фаза 1: зафиксирован передний фронт (0 -> 1). Сохраняем время старта и ждем спад импульса
        dev->rising_edge = captured_val;
        dev->waiting_falling = true;
    } else {
        // Фаза 2: зафиксирован задний фронт (1 -> 0) или сработал программный триггер ошибки
        uint32_t pulse_mcs;
        if (c->echo_port->IDR & c->echo_pin_mask) {
            // Если уровень на линии всё ещё высокий, фиксируем ошибку зависания / выхода за диапазон
            pulse_mcs = HC_SR04_EVENT_OUT_OF_RANGE;
        } else {
            // Беззнаковое 16-битное вычитание корректно вычисляет длительность даже при переполнении CNT через 0xFFFF
            pulse_mcs = (uint16_t)(captured_val - dev->rising_edge);
        }

        // Завершаем цикл измерения и уведомляем приложение через коллбэк
        dev->waiting_falling = false;
        dev->is_busy = false;
        dev->last_measurement = pulse_mcs;

        HC_SR04_MeasureCallback(dev, pulse_mcs);
    }
}
