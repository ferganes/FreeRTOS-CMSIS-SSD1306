/**
 * @file board.c
 * @brief Реализация функций инициализации аппаратной части платы и обработчиков прерываний.
 */

#include "board.h"
#include "hc_sr04.h"
#include "I2C.h"
#include "ssd1306.h"

/**
 * @brief Статическая конфигурация заднего ультразвукового датчика HC-SR04.
 *
 * Использует таймер TIM2 (канал 2) с частотой тактирования 84 МГц.
 */
static const HC_SR04_Config_t sensor_lidar_rear_cfg = {
    .tim           = TIM2,
    .tim_clk_hz    = 84000000U,
    .irqn          = TIM2_IRQn,
    .echo_tim_ch   = HC_SR04_TIM_CH2,
    .trig_port     = HC_SR04_TRIG_PORT,
    .trig_pin_mask = (1U << HC_SR04_TRIG_PIN),
    .echo_port     = HC_SR04_ECHO_PORT,
    .echo_pin_mask = (1U << HC_SR04_ECHO_PIN),
};

/**
 * @brief Рабочая структура состояния заднего датчика расстояния.
 */
HC_SR04_t front_lidar_sensor;

/**
 * @brief Обработчик прерывания таймера TIM2.
 *
 * Передает управление драйверу HC-SR04 для фиксации фронтов сигнала Echo.
 */
void TIM2_IRQHandler(void) {
    HC_SR04_IRQHandler(&front_lidar_sensor);
    /* Зарезервировано для подключения дополнительных датчиков на другие каналы TIM2:
     * HC_SR04_IRQHandler(&sensor_left);
     * HC_SR04_IRQHandler(&sensor_right);
     */
}

void Board_Pins_Init(void) {
    /* Таблица конфигурации всех используемых выводов платы */
    GPIO_PinInit_t pins[] = {
        /* Ультразвуковой датчик: выход запуска (Trig) и вход захвата таймера (Echo, AF1 -> TIM2) */
        {.port = HC_SR04_TRIG_PORT, .pin = HC_SR04_TRIG_PIN, .mode = GPIO_MODE_OUTPUT, .otype = GPIO_OTYPE_PP, .speed = GPIO_SPEED_VERY_HIGH, .pupd = GPIO_PUPD_NONE, .af = 0U},
        {.port = HC_SR04_ECHO_PORT, .pin = HC_SR04_ECHO_PIN, .mode = GPIO_MODE_AF,     .otype = GPIO_OTYPE_PP, .speed = GPIO_SPEED_LOW,       .pupd = GPIO_PUPD_DOWN, .af = 1U},

        /* Исполнительный механизм и встроенный светодиод индикации */
        {.port = ACTUATOR_PORT,     .pin = ACTUATOR_PIN,     .mode = GPIO_MODE_OUTPUT, .otype = GPIO_OTYPE_PP, .speed = GPIO_SPEED_LOW,       .pupd = GPIO_PUPD_NONE, .af = 0U},
        {.port = ONBOARD_LED_PORT,  .pin = ONBOARD_LED_PIN,  .mode = GPIO_MODE_OUTPUT, .otype = GPIO_OTYPE_PP, .speed = GPIO_SPEED_LOW,       .pupd = GPIO_PUPD_NONE, .af = 0U},

        /* Шина I2C1: открытый сток (Open-Drain) с внутренней подтяжкой к питанию, AF4 */
        {.port = I2C_SCL_PORT,      .pin = I2C_SCL_PIN,      .mode = GPIO_MODE_AF,     .otype = GPIO_OTYPE_OD, .speed = GPIO_SPEED_VERY_HIGH, .pupd = GPIO_PUPD_UP,   .af = 4U},
        {.port = I2C_SDA_PORT,      .pin = I2C_SDA_PIN,      .mode = GPIO_MODE_AF,     .otype = GPIO_OTYPE_OD, .speed = GPIO_SPEED_VERY_HIGH, .pupd = GPIO_PUPD_UP,   .af = 4U},
    };

    uint8_t len = sizeof(pins) / sizeof(pins[0]);

    /* Последовательная инициализация каждого пина из таблицы */
    for (int i = 0; i < len; i++) {
        GPIO_PinInit(&pins[i]);
    }
}

void Board_Peripheral_Init(void) {
    /* Установка безопасного начального состояния выходов (выключено) */
    Board_Led_Off();
    Board_Actuator_Off();

    /* Инициализация шины I2C1 в быстром режиме (400 кГц) */
    I2Cx_init(I2C1, FAST_MODE);

    /* Инициализация OLED-дисплея SSD1306 по шине I2C */
    SSD1306_Init();

    /* Инициализация драйвера и таймера для заднего датчика HC-SR04 */
    HC_SR04_Init(&front_lidar_sensor, &sensor_lidar_rear_cfg);
}

void Board_Display_And_I2Cx_Recover(void) {
    /* Перезапуск контроллера I2C1 и повторная отправка последовательности инициализации экрана */
    I2Cx_init(I2C1, FAST_MODE);
    SSD1306_Init();
}