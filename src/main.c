#include "stm32f4xx.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

// Собственные 
#include "framebuffer.h"
#include "tasks.h"
#include "clock.h"
#include "gpio.h" 
#include "I2C.h"
#include "DMA.h"
#include "ssd1306.h"
#include "hc_sr04.h"

// Настройки для SN1 датчика HC_SR04
#define SN1_TRIG_PORT                   GPIOA
#define SN1_ECHO_PORT                   GPIOA
#define SN1_TRIG_PIN                    0U
#define SN1_ECHO_PIN                    1U
#define SN1_ECHO_TIM_AF                 1U      // AF1 для TIM2_CH2 на пине PA1
#define SN1_APB1_TIM_CLK_HZ             84000000U // 84 МГц

// Инициализация пина светодиода (PC13)
static void led_init(void) {
    GPIO_PinInit_t led_cfg = {
        .port  = GPIOC,
        .pin   = 13,
        .mode  = GPIO_MODE_OUTPUT,
        .otype = GPIO_OTYPE_PP,
        .speed = GPIO_SPEED_LOW,
        .pupd  = GPIO_PUPD_NONE,
        .af    = 0
    };
    GPIO_PinInit(&led_cfg);
    GPIO_SetPin(GPIOC, 13);
}

/* Инициализация и создание SN1 датчика HC_SR04 */
static const HC_SR04_Config_t us_lidar_cfg = {
    .trig_port = SN1_TRIG_PORT,
    .echo_port = SN1_ECHO_PORT,   
    .trig_pin = SN1_TRIG_PIN,
    .echo_pin = SN1_ECHO_PIN,
    .echo_tim_af = SN1_ECHO_TIM_AF,
    .echo_tim_ch = HC_SR04_TIM_CH2,
    .tim = TIM2,
    .tim_clk_hz = SN1_APB1_TIM_CLK_HZ,
    .irqn = TIM2_IRQn 
};

HC_SR04_t us_lidar;

void TIM2_IRQHandler(void) {
    HC_SR04_IRQHandler(&us_lidar);
}

/**/

static void engine_start_led_init(void){

    GPIO_PinInit_t led_cfg = {
        .port  = GPIOB,
        .pin   = 5,
        .mode  = GPIO_MODE_OUTPUT,
        .otype = GPIO_OTYPE_PP,
        .speed = GPIO_SPEED_LOW,
        .pupd  = GPIO_PUPD_NONE,
        .af    = 0
    };
    
    GPIO_PinInit(&led_cfg);
    GPIO_ResetPin(GPIOB, 5);
}

int main(void) {

    // Переключаем ядро на 84 МГц
    SystemClock_Config();

    // Power-On Reset для переходных процессов
    volatile uint32_t delay_counter = 500000;
    while (delay_counter--) { __NOP(); }

    // Тактирование периферии
    PeriphClock_Init();
    
    // Настройка GPIO пинов для дисплея на I2C1 (PB6 - SCL, PB7 - SDA)
    GPIO_init_I2Cx_pin(GPIOB, 6);
    GPIO_init_I2Cx_pin(GPIOB, 7);

    engine_start_led_init();
    
    // Тестовый светодиод, убрать потом
    led_init();
    
    // Настройка I2C1
    I2Cx_init(I2C1, FAST_MODE);
  
    DMA_init();

    // Дисплей
    SSD1306_Init();

    // Датчик HC_SR04
    HC_SR04_Init(&us_lidar, &us_lidar_cfg);
   
    Tasks_Create();

    // Запуск планировщика FreeRTOS
    vTaskStartScheduler();

    // Сюда программа никогда не должна дойти
    while (1) {}
}