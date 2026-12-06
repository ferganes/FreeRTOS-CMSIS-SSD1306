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
#include "ssd1306.h"
#include "hc_sr04.h"


static void board_pins_init(void) {

    GPIO_PinInit_t pins[] = {
        {.port = GPIOA, .pin = 0U, .mode = GPIO_MODE_OUTPUT, .otype = GPIO_OTYPE_PP, .speed = GPIO_SPEED_VERY_HIGH, .pupd = GPIO_PUPD_NONE, .af = 0U,}, // trig
        {.port = GPIOA, .pin = 1U, .mode = GPIO_MODE_AF, .otype = GPIO_OTYPE_PP, .speed = GPIO_SPEED_LOW, .pupd = GPIO_PUPD_DOWN, .af = 1U,}, // echo
        {.port = GPIOB, .pin = 5U, .mode = GPIO_MODE_OUTPUT, .otype = GPIO_OTYPE_PP, .speed = GPIO_SPEED_LOW, .pupd = GPIO_PUPD_NONE, .af = 0U}, // actuator task led
        {.port = GPIOC, .pin = 13, .mode = GPIO_MODE_OUTPUT, .otype = GPIO_OTYPE_PP, .speed = GPIO_SPEED_LOW, .pupd  = GPIO_PUPD_NONE, .af = 0U}, // PC13 led
        {.port = GPIOB, .pin = 6U, .mode = GPIO_MODE_AF, .otype = GPIO_OTYPE_OD, .speed = GPIO_SPEED_VERY_HIGH, .pupd  = GPIO_PUPD_UP, .af = 4U}, // I2C1_SCL (AF4)
        {.port = GPIOB, .pin = 7U, .mode = GPIO_MODE_AF, .otype = GPIO_OTYPE_OD, .speed = GPIO_SPEED_VERY_HIGH, .pupd  = GPIO_PUPD_UP, .af = 4U}, // I2C1_SDA (AF4)

    };

                //     .port  = GPIOx,
                // .pin   = pin,
                // .mode  = GPIO_MODE_AF,
                // .otype = GPIO_OTYPE_OD,
                // .speed = GPIO_SPEED_VERY_HIGH,
                // .pupd  = GPIO_PUPD_UP,
                // .af    = allowed_i2c_pins[i].af

    uint8_t len = sizeof(pins) / sizeof(pins[0]);

    for(int i = 0; i < len; i++) {
        GPIO_PinInit(&pins[i]);
    }

}

// Экземпляр датчика HC_SR04
static const HC_SR04_Config_t us_lidar_cfg = {
    .tim = TIM2,
    .tim_clk_hz = 84000000U,
    .irqn = TIM2_IRQn,
    .echo_tim_ch = HC_SR04_TIM_CH2,
    .trig_port = GPIOA,
    .trig_pin_mask = (1U << 0),
    .echo_port = GPIOA,
    .echo_pin_mask = (1U << 1),
};

HC_SR04_t us_lidar;

void TIM2_IRQHandler(void) {
    HC_SR04_IRQHandler(&us_lidar);
}

int main(void) {

    // Переключаем ядро на 84 МГц
    SystemClock_Config();

    // Power-On Reset для переходных процессов
    volatile uint32_t delay_counter = 500000;
    while (delay_counter--) { __NOP(); }

    // Тактирование периферии
    PeriphClock_Init();

    board_pins_init();
    
    // Настройка GPIO пинов для дисплея на I2C1 (PB6 - SCL, PB7 - SDA)
    GPIO_SetPin(GPIOB, 6);
    GPIO_SetPin(GPIOB, 7);

    // reset actuator led task
    GPIO_ResetPin(GPIOB, 5); 

    // integrated led PC13
    GPIO_SetPin(GPIOC, 13);
    
    // Настройка I2C1
    I2Cx_init(I2C1, FAST_MODE);
  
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