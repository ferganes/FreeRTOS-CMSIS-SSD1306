#ifndef BOARD_H
#define BOARD_H

#include "gpio.h"
#include "hc_sr04.h"

#define I2C_SCL_PORT GPIOB
#define I2C_SDA_PORT GPIOB
#define I2C_SCL_PIN 6U
#define I2C_SDA_PIN 7U

#define ONBOARD_LED_PORT GPIOC
#define ONBOARD_LED_PIN 13U

#define ACTUATOR_PORT GPIOB
#define ACTUATOR_PIN 5U

#define HC_SR04_TRIG_PORT GPIOA
#define HC_SR04_ECHO_PORT GPIOA

#define HC_SR04_TRIG_PIN 0U
#define HC_SR04_ECHO_PIN 1U

extern HC_SR04_t sensor_lidar_rear;

static inline void Board_Actuator_On(void) {
    GPIO_SetPin(ACTUATOR_PORT, ACTUATOR_PIN);
}

static inline void Board_Actuator_Off(void) {
    GPIO_ResetPin(ACTUATOR_PORT, ACTUATOR_PIN);
}

static inline void Board_Led_On(void) {
    GPIO_ResetPin(ONBOARD_LED_PORT, ONBOARD_LED_PIN);
}

static inline void Board_Led_Off(void) {
    GPIO_SetPin(ONBOARD_LED_PORT, ONBOARD_LED_PIN);
}

void Board_Pins_Init(void);
void Board_Peripheral_Init(void);
void Board_Display_And_I2Cx_Recover(void);
void TIM2_IRQHandler(void);


#endif