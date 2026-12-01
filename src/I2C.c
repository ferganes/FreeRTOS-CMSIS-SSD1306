#include "I2C.h"
#include <stdbool.h>
#include <stdint.h>
#include "gpio.h"

typedef struct {
    GPIO_TypeDef *port;
    uint8_t pin;
    uint8_t af;
} I2C_PinConfig_t;

// Пины I2Cx для STM32F401CC
static const I2C_PinConfig_t allowed_i2c_pins[] = {

    // I2C1
    {GPIOB, 6, 4},  // I2C1_SCL (AF4)
    {GPIOB, 7, 4},  // I2C1_SDA (AF4)
    {GPIOB, 8, 4},  // I2C1_SCL (AF4)
    {GPIOB, 9, 4},  // I2C1_SDA (AF4)

    // I2C2
    {GPIOB, 10, 4}, // I2C2_SCL (AF4)
    {GPIOB, 3,  9}, // I2C2_SDA (AF9)

    // I2C3
    {GPIOA, 8, 4},  // I2C3_SCL (AF4)
    {GPIOB, 4, 9}   // I2C3_SDA (AF9)
};

// Настройка GPIOx для I2Cx по переданному пину
bool GPIO_init_I2Cx_pin(GPIO_TypeDef *GPIOx, uint8_t pin) {
    uint8_t count = sizeof(allowed_i2c_pins) / sizeof(allowed_i2c_pins[0]);

    for (uint8_t i = 0; i < count; i++){

        if (allowed_i2c_pins[i].port == GPIOx && allowed_i2c_pins[i].pin == pin){

            GPIO_PinInit_t cfg = {
                .port  = GPIOx,
                .pin   = pin,
                .mode  = GPIO_MODE_AF,
                .otype = GPIO_OTYPE_OD,
                .speed = GPIO_SPEED_VERY_HIGH,
                .pupd  = GPIO_PUPD_UP,
                .af    = allowed_i2c_pins[i].af
            };
            
            return GPIO_PinInit(&cfg);
        }
    }
    return false;
}

// Инициализация I2C
void I2Cx_init(I2C_TypeDef *I2Cx) {

    // Вычисляем реальную частоту шины APB1
    uint32_t ppre1 = (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
    uint32_t apb1_clk = SystemCoreClock;
    if (ppre1 >= 4U) {
        apb1_clk = SystemCoreClock >> (ppre1 - 3U); // Делим на 2, 4, 8 или 16
    }
    uint32_t apb1_mhz = apb1_clk / 1000000U;

    // Сброс модуля I2C
    I2Cx->CR1 &= ~I2C_CR1_PE;
    I2Cx->CR1 |=  I2C_CR1_SWRST;
    I2Cx->CR1 &= ~I2C_CR1_SWRST;

    // Частота периферии в МГц (2..50 МГц)
    I2Cx->CR2 &= ~I2C_CR2_FREQ;
    I2Cx->CR2 |= (apb1_mhz & I2C_CR2_FREQ);

    // Расчет CCR и TRISE для Fast Mode (400 кГц, DUTY = 0 -> T_high / T_low = 1/2)
    // Формула из Reference Manual: CCR = F_APB1 / (3 * 400000)    
    uint32_t ccr = apb1_clk / (3U * 400000U);
    if (ccr < 1U) {
        ccr = 1U;
    }

    I2Cx->CCR &= ~(I2C_CCR_CCR | I2C_CCR_DUTY);
    I2Cx->CCR |= I2C_CCR_FS | (ccr & I2C_CCR_CCR);

    // Формула для Fast Mode (макс. время фронта 300 нс): TRISE = (F_APB1_MHz * 300 / 1000) + 1
    I2Cx->TRISE = ((apb1_mhz * 300U) / 1000U) + 1U;

    // Включаем модуль
    I2Cx->CR1 |= I2C_CR1_PE;
}

// Подготовка I2C к передаче данных, при ошибке вернется статус из i2c_status_t
i2c_status_t I2Cx_StartTransfer(I2C_TypeDef *I2Cx, uint8_t device_addr, uint8_t reg_byte){
    
    // Ожидание освобождения шины
    I2C_WAIT_OR_RETURN((I2Cx->SR2 & I2C_SR2_BUSY), I2C_ERR_BUSY_TIMEOUT);
    
    // Формирование START-условия
    I2Cx->CR1 |= I2C_CR1_START;
    I2C_WAIT_OR_RETURN(!(I2Cx->SR1 & I2C_SR1_SB), I2C_ERR_START_TIMEOUT);
    
    // Отправка адреса устройства
    I2Cx->DR = device_addr;

    // Ожидание флага AF в ADDR с перехватом NACK
    volatile uint32_t timeout = I2C_WAIT_TIMEOUT;
    while (!(I2Cx->SR1 & I2C_SR1_ADDR)) {
        if (I2Cx->SR1 & I2C_SR1_AF) {
            I2Cx->SR1 &= ~I2C_SR1_AF; // Сбрасываем аппаратный флаг ошибки
            I2Cx->CR1 |= I2C_CR1_STOP; // Освобождаем шину через STOP
            return I2C_ERR_NACK;
        }
        if (--timeout == 0) {
            return I2C_ERR_ADDR_TIMEOUT;
        }
    }

    // Очистка флага ADDR чтением SR1 и SR2
    (void)I2Cx->SR1; 
    (void)I2Cx->SR2;

    // Ожидание очистки регистра данных и отправка управляющего байта
    I2C_WAIT_OR_RETURN(!(I2Cx->SR1 & I2C_SR1_TXE), I2C_ERR_TXE_REG_TIMEOUT);
    I2Cx->DR = reg_byte;
    I2C_WAIT_OR_RETURN(!(I2Cx->SR1 & I2C_SR1_TXE), I2C_ERR_TXE_DATA_TIMEOUT);

    return I2C_OK;
}

// Останов I2C по BTF
i2c_status_t I2Cx_StopTransfer(I2C_TypeDef *I2Cx){

    I2C_WAIT_OR_RETURN(!(I2Cx->SR1 & I2C_SR1_TXE), I2C_ERR_TXE_STOP_TIMEOUT);
    I2C_WAIT_OR_RETURN(!(I2Cx->SR1 & I2C_SR1_BTF), I2C_ERR_BTF_TIMEOUT);
    I2Cx->CR1 |= I2C_CR1_STOP;

    return I2C_OK;
}

// Отправка команды в I2C периферию
i2c_status_t I2Cx_SendCmd(I2C_TypeDef *I2Cx, uint8_t device_addr, uint8_t reg_byte, uint8_t cmd){    
    i2c_status_t status = I2Cx_StartTransfer(I2Cx, device_addr, reg_byte);    
    if (status != I2C_OK) {
        return status;
    } 
    I2Cx->DR = cmd;

    return I2Cx_StopTransfer(I2Cx);
}

