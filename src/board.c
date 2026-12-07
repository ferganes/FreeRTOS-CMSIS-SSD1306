#include "board.h"
#include "hc_sr04.h"
#include "I2C.h"
#include "ssd1306.h"


// Экземпляр датчика HC_SR04
static const HC_SR04_Config_t sensor_lidar_rear_cfg = {
    .tim = TIM2,
    .tim_clk_hz = 84000000U,
    .irqn = TIM2_IRQn,
    .echo_tim_ch = HC_SR04_TIM_CH2,
    .trig_port = HC_SR04_TRIG_PORT,
    .trig_pin_mask = (1U << HC_SR04_TRIG_PIN),
    .echo_port = HC_SR04_ECHO_PORT,
    .echo_pin_mask = (1U << HC_SR04_ECHO_PIN),
};

HC_SR04_t sensor_lidar_rear;

void TIM2_IRQHandler(void) {
    HC_SR04_IRQHandler(&sensor_lidar_rear);
    // HC_SR04_IRQHandler(&sensor_left);
    // HC_SR04_IRQHandler(&sensor_right);
}

void Board_Pins_Init(void) {

    GPIO_PinInit_t pins[] = {
        {.port = HC_SR04_TRIG_PORT, .pin = HC_SR04_TRIG_PIN, .mode = GPIO_MODE_OUTPUT, .otype = GPIO_OTYPE_PP, .speed = GPIO_SPEED_VERY_HIGH, .pupd = GPIO_PUPD_NONE, .af = 0U,}, // trig
        {.port = HC_SR04_ECHO_PORT, .pin = HC_SR04_ECHO_PIN, .mode = GPIO_MODE_AF, .otype = GPIO_OTYPE_PP, .speed = GPIO_SPEED_LOW, .pupd = GPIO_PUPD_DOWN, .af = 1U,}, // echo
        {.port = ACTUATOR_PORT, .pin = ACTUATOR_PIN, .mode = GPIO_MODE_OUTPUT, .otype = GPIO_OTYPE_PP, .speed = GPIO_SPEED_LOW, .pupd = GPIO_PUPD_NONE, .af = 0U}, // actuator task led
        {.port = ONBOARD_LED_PORT, .pin = ONBOARD_LED_PIN, .mode = GPIO_MODE_OUTPUT, .otype = GPIO_OTYPE_PP, .speed = GPIO_SPEED_LOW, .pupd  = GPIO_PUPD_NONE, .af = 0U}, // PC13 led
        {.port = I2C_SCL_PORT, .pin = I2C_SCL_PIN, .mode = GPIO_MODE_AF, .otype = GPIO_OTYPE_OD, .speed = GPIO_SPEED_VERY_HIGH, .pupd  = GPIO_PUPD_UP, .af = 4U}, // I2C1_SCL (AF4)
        {.port = I2C_SDA_PORT, .pin = I2C_SDA_PIN, .mode = GPIO_MODE_AF, .otype = GPIO_OTYPE_OD, .speed = GPIO_SPEED_VERY_HIGH, .pupd  = GPIO_PUPD_UP, .af = 4U}, // I2C1_SDA (AF4)

    };

    uint8_t len = sizeof(pins) / sizeof(pins[0]);

    for(int i = 0; i < len; i++) {
        GPIO_PinInit(&pins[i]);
    }
}

void Board_Peripheral_Init(void){

    // Onboard led PC13
    Board_Led_Off();

    // reset actuator led task
    Board_Actuator_Off();

    // Настройка I2C1
    I2Cx_init(I2C1, FAST_MODE);

    // Дисплей SSD1306
    SSD1306_Init();
        
    // Датчик HC_SR04
    HC_SR04_Init(&sensor_lidar_rear, &sensor_lidar_rear_cfg);
}

void Board_Display_And_I2Cx_Recover(void){
    I2Cx_init(I2C1, FAST_MODE);
    SSD1306_Init();
}