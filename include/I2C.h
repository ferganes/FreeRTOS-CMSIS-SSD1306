#ifndef I2C_H
#define I2C_H

#include "stm32f4xx.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    I2C_OK              = 0,
    I2C_ERR_BUSY        = 1,
    I2C_ERR_NACK        = 2,
    I2C_ERR_BUS         = 3,
    I2C_ERR_TIMEOUT     = 4,
    I2C_ERR_MAX_ERR_NUM
} i2c_status_t;

typedef enum {
    STANDARD_MODE = 100000U,
    FAST_MODE     = 400000U
} i2c_speed_t;

bool GPIO_init_I2Cx_pin(GPIO_TypeDef *GPIOx, uint8_t pin);
void I2Cx_init(I2C_TypeDef *I2Cx, i2c_speed_t speed);

// Функция отправки. Короткие пакеты отправляет напрямую, длинные — через DMA. DMA привязано к I2C1
i2c_status_t I2Cx_Write(I2C_TypeDef *I2Cx, uint8_t dev_addr, uint8_t reg_byte, const uint8_t *data, uint16_t size);

#endif