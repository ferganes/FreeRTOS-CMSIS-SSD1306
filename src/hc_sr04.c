#include "hc_sr04.h"
#include "stm32f4xx.h"
#include "FreeRTOS.h"
#include "task.h"
#include "gpio.h"

// Настройки пинов подключения
#define TRIG_PORT                   GPIOA
#define TRIG_PIN                    0U
#define ECHO_PORT                   GPIOA
#define ECHO_PIN                    1U
#define ECHO_TIM_AF                 1U      // AF1 для TIM2_CH2 на пине PA1

// Параметры таймера и прерываний
#define TIM2_TARGET_FREQ_HZ         1000000U    // 1 МГц -> 1 тик = 1 мкс
#define TIM2_MAX_ARR                0xFFFFFFFFU // 32-битный счетчик без переполнения
#define TIM2_IC_FILTER_8_SAMPLES    3U          // Цифровой фильтр ICxF = 0011 (8 тактов)
#define TIM2_IRQ_PRIORITY           6U          // Ниже configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY (5)

// Паспортные константы датчика HC-SR04
#define HC_SR04_TRIG_PULSE_US       12U     // Импульс запуска (по даташиту >= 10 мкс), выбрано 12 мкс
#define HC_SR04_ECHO_TIMEOUT_MS     100U    // Таймаут ожидания ответа от датчика
#define HC_SR04_MIN_DIST_MM         20U     // Минимальная дистанция (2 см)
#define HC_SR04_MAX_DIST_MM         4000U   // Максимальная дистанция 4м (4000 мм)
#define SOUND_SPEED_DIVISOR         58U     // Коэффициент перевода мкс в см (туда-обратно)
#define CM_TO_MM_MULTIPLIER         10U     // Перевод сантиметров в миллиметры


static volatile TaskHandle_t waiting_task_handle = NULL;
static volatile uint32_t echo_pulse_us = 0;

static void TIM2_Capture_Init(void){

    // Расчет частоты таймера TIM2 на шине APB1 (с учетом аппаратного удвоителя при PPRE1 >= 4)
    uint32_t ppre1 = (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
    uint32_t tim2_clk = (ppre1 >= 4U) ? ((SystemCoreClock >> (ppre1 - 3U)) * 2U) : SystemCoreClock;

    TIM2->CR1 &= ~TIM_CR1_CEN;
    TIM2->PSC = (tim2_clk / TIM2_TARGET_FREQ_HZ) - 1U;
    TIM2->ARR = TIM2_MAX_ARR;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0;

    // Отключаем каналы перед настройкой маршрутизации входов
    TIM2->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC1P | TIM_CCER_CC1NP | TIM_CCER_CC2P | TIM_CCER_CC2NP);

    // Канал 2: прямой вход от TI2 (CC2S = 01) -> захват переднего фронта
    // Канал 1: перекрестный вход от TI2 (CC1S = 10) -> захват заднего фронта
    TIM2->CCMR1 = (TIM2->CCMR1 & ~(TIM_CCMR1_CC1S | TIM_CCMR1_IC1F | TIM_CCMR1_CC2S | TIM_CCMR1_IC2F))

                | TIM_CCMR1_CC2S_0 | (TIM2_IC_FILTER_8_SAMPLES << TIM_CCMR1_IC2F_Pos)
                | TIM_CCMR1_CC1S_1 | (TIM2_IC_FILTER_8_SAMPLES << TIM_CCMR1_IC1F_Pos);

    // Канал 2 — передний фронт (CC2P = 0), Канал 1 — задний фронт (CC1P = 1)
    TIM2->CCER |= TIM_CCER_CC1P | TIM_CCER_CC1E | TIM_CCER_CC2E;

    // Прерывание разрешаем только по заднему фронту (Канал 1)
    TIM2->SR = ~(TIM_SR_CC1IF | TIM_SR_CC2IF | TIM_SR_CC1OF | TIM_SR_CC2OF);
    TIM2->DIER |= TIM_DIER_CC1IE;

    NVIC_SetPriority(TIM2_IRQn, TIM2_IRQ_PRIORITY);
    NVIC_EnableIRQ(TIM2_IRQn);

    TIM2->CR1 |= TIM_CR1_CEN;
}

void HC_SR04_Init(void){

    // PA0 (Trig) -> Output Push-Pull
    GPIO_PinInit_t trig_cfg = { 
        TRIG_PORT, 
        TRIG_PIN, 
        GPIO_MODE_OUTPUT, 
        GPIO_OTYPE_PP, 
        GPIO_SPEED_VERY_HIGH, 
        GPIO_PUPD_NONE,
        0
    };

    GPIO_PinInit(&trig_cfg);
    GPIO_ResetPin(TRIG_PORT, TRIG_PIN);

    // PA1 (Echo) -> AF1 (TIM2_CH2) с подтяжкой к земле от наводок
    GPIO_PinInit_t echo_cfg = { 
        ECHO_PORT, 
        ECHO_PIN, 
        GPIO_MODE_AF, 
        GPIO_OTYPE_PP, 
        GPIO_SPEED_LOW, 
        GPIO_PUPD_DOWN, 
        ECHO_TIM_AF
    };
    
    GPIO_PinInit(&echo_cfg);

    TIM2_Capture_Init();
}

hc_sr04_status_t HC_SR04_MeasureMM(uint32_t *distance_mm){

    if (distance_mm == NULL) {
        return HC_SR04_ERR_TIMEOUT;
    }

    // Проверка на «зависший» в единице сигнал Echo от предыдущего потерянного эха
    if (ECHO_PORT->IDR & (1U << ECHO_PIN)) {
        return HC_SR04_ERR_OUT_OF_RANGE;
    }

    // Сброс флагов захвата перед новым измерением
    TIM2->SR = ~(TIM_SR_CC1IF | TIM_SR_CC2IF | TIM_SR_CC1OF | TIM_SR_CC2OF);

    waiting_task_handle = xTaskGetCurrentTaskHandle();
    xTaskNotifyStateClear(NULL);

    // Формирование стартового импульса Trig
    GPIO_SetPin(TRIG_PORT, TRIG_PIN);
    uint32_t start_us = TIM2->CNT;
    while ((TIM2->CNT - start_us) < HC_SR04_TRIG_PULSE_US) {}
    GPIO_ResetPin(TRIG_PORT, TRIG_PIN);

    // Перевод задачи в сон до прихода заднего фронта Echo
    uint32_t notified = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(HC_SR04_ECHO_TIMEOUT_MS));
    waiting_task_handle = NULL;

    if (notified == 0) {
        return HC_SR04_ERR_TIMEOUT;
    }

    uint32_t dist = (echo_pulse_us * CM_TO_MM_MULTIPLIER) / SOUND_SPEED_DIVISOR;
    if (dist < HC_SR04_MIN_DIST_MM || dist > HC_SR04_MAX_DIST_MM) {
        return HC_SR04_ERR_OUT_OF_RANGE;
    }

    *distance_mm = dist;
    return HC_SR04_OK;
}

void TIM2_IRQHandler(void){

    if (TIM2->SR & TIM_SR_CC1IF){

        uint32_t falling_edge = TIM2->CCR1; // Сбрасывает CC1IF
        uint32_t rising_edge  = TIM2->CCR2; // Сбрасывает CC2IF

        echo_pulse_us = falling_edge - rising_edge;

        BaseType_t xHigherPriorityTaskWoken = pdFALSE;

        if (waiting_task_handle != NULL){
            vTaskNotifyGiveFromISR(waiting_task_handle, &xHigherPriorityTaskWoken);
        }

        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}
