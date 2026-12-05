#include "I2C.h"
#include "gpio.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include <stdbool.h>
#include <stdint.h>

#include "task.h"

#define I2C_WAIT_TIMEOUT    50000U
#define I2C_DMA_THRESHOLD   4U      // Пакеты больше 4 байт для I2C1 пойдут через DMA
#define I2C_DMA_TIMEOUT_MS  500U    // Таймаут ожидания завершения DMA

typedef struct {
    GPIO_TypeDef *port;
    uint8_t pin;
    uint8_t af;
} I2C_PinConfig_t;

static const I2C_PinConfig_t allowed_i2c_pins[] = {
    {GPIOB, 6, 4},  // I2C1_SCL (AF4)
    {GPIOB, 7, 4},  // I2C1_SDA (AF4)
    {GPIOB, 8, 4},  // I2C1_SCL (AF4)
    {GPIOB, 9, 4},  // I2C1_SDA (AF4)
    {GPIOB, 10, 4}, // I2C2_SCL (AF4)
    {GPIOB, 3,  9}, // I2C2_SDA (AF9)
    {GPIOA, 8, 4},  // I2C3_SCL (AF4)
    {GPIOB, 4, 9}   // I2C3_SDA (AF9)
};

// Внутренний семафор для синхронизации прерывания DMA с вызывающей задачей
static SemaphoreHandle_t i2c1_dma_sem = NULL;

// Внутреннее ожидание флага с контролем NACK и ошибок шины
static i2c_status_t i2c_wait_flag(I2C_TypeDef *I2Cx, volatile uint32_t *reg, uint32_t mask, bool wait_set) {

    volatile uint32_t timeout = I2C_WAIT_TIMEOUT;

    while (((*reg & mask) != 0U) != wait_set) {
        if (I2Cx->SR1 & I2C_SR1_AF) {
            I2Cx->SR1 &= ~I2C_SR1_AF;
            return I2C_ERR_NACK;
        }
        if (I2Cx->SR1 & (I2C_SR1_BERR | I2C_SR1_ARLO)) {
            I2Cx->SR1 &= ~(I2C_SR1_BERR | I2C_SR1_ARLO);
            return I2C_ERR_BUS;
        }
        if (--timeout == 0U) {
            return I2C_ERR_TIMEOUT;
        }
    }
    return I2C_OK;
}

// Инициализация DMA1 Stream 6, Channel 1 -> I2C1_TX
static void i2c1_dma_init(void) {

    if (i2c1_dma_sem == NULL) {
        i2c1_dma_sem = xSemaphoreCreateBinary();
    }

    DMA1_Stream6->CR &= ~DMA_SxCR_EN;

    while (DMA1_Stream6->CR & DMA_SxCR_EN);

    DMA1->HIFCR = DMA_HIFCR_CTCIF6 | DMA_HIFCR_CHTIF6 | DMA_HIFCR_CTEIF6 | DMA_HIFCR_CDMEIF6 | DMA_HIFCR_CFEIF6;

    DMA1_Stream6->PAR = (uint32_t)&(I2C1->DR);

    DMA1_Stream6->CR  = (1U << DMA_SxCR_CHSEL_Pos) | // Channel 1 (I2C1_TX)
                        DMA_SxCR_DIR_0             | // Memory-to-Peripheral
                        DMA_SxCR_MINC              | // Инкремент памяти
                        DMA_SxCR_TCIE;               // Прерывание по завершению (Transfer Complete)

    NVIC_SetPriority(DMA1_Stream6_IRQn, 5);
    NVIC_EnableIRQ(DMA1_Stream6_IRQn);
}

bool GPIO_init_I2Cx_pin(GPIO_TypeDef *GPIOx, uint8_t pin) {

    uint8_t count = sizeof(allowed_i2c_pins) / sizeof(allowed_i2c_pins[0]);

    for (uint8_t i = 0; i < count; i++) {
        if (allowed_i2c_pins[i].port == GPIOx && allowed_i2c_pins[i].pin == pin) {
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

void I2Cx_init(I2C_TypeDef *I2Cx, i2c_speed_t speed) {

    uint32_t ppre1 = (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
    uint32_t apb1_clk = SystemCoreClock;

    if (ppre1 >= 4U) {
        apb1_clk = SystemCoreClock >> (ppre1 - 3U);
    }
    uint32_t apb1_mhz = apb1_clk / 1000000U;

    I2Cx->CR1 &= ~I2C_CR1_PE;
    I2Cx->CR1 |=  I2C_CR1_SWRST;
    I2Cx->CR1 &= ~I2C_CR1_SWRST;

    I2Cx->CR2 &= ~I2C_CR2_FREQ;
    I2Cx->CR2 |= (apb1_mhz & I2C_CR2_FREQ);

    I2Cx->CCR &= ~(I2C_CCR_CCR | I2C_CCR_DUTY | I2C_CCR_FS);

    if (speed == FAST_MODE) {
        uint32_t ccr = apb1_clk / (3U * 400000U);
        if (ccr < 1U) ccr = 1U;
        I2Cx->CCR |= I2C_CCR_FS | (ccr & I2C_CCR_CCR);
        I2Cx->TRISE = ((apb1_mhz * 300U) / 1000U) + 1U;
    } else {
        uint32_t ccr = apb1_clk / (2U * 100000U);
        if (ccr < 4U) ccr = 4U;
        I2Cx->CCR |= (ccr & I2C_CCR_CCR);
        I2Cx->TRISE = apb1_mhz + 1U;
    }

    I2Cx->CR1 |= I2C_CR1_PE;

    // Если инициализируется I2C1 — настраиваем его DMA-поток
    if (I2Cx == I2C1) {
        i2c1_dma_init();
    }
}

i2c_status_t I2Cx_Write(I2C_TypeDef *I2Cx, uint8_t dev_addr, uint8_t reg_byte, const uint8_t *data, uint16_t size) {
    
    i2c_status_t status;

    // Ждем освобождения шины
    if (i2c_wait_flag(I2Cx, &I2Cx->SR2, I2C_SR2_BUSY, false) != I2C_OK) {
        return I2C_ERR_BUSY;
    }

    // Старт передачи
    I2Cx->CR1 |= I2C_CR1_START;
    status = i2c_wait_flag(I2Cx, &I2Cx->SR1, I2C_SR1_SB, true);
    if (status != I2C_OK) goto error;

    // Отправляем адрес устройства
    I2Cx->DR = (uint8_t)(dev_addr & ~0x01U);

    status = i2c_wait_flag(I2Cx, &I2Cx->SR1, I2C_SR1_ADDR, true);
    if (status != I2C_OK) goto error;

    // Сбрасываем ADDR
    (void)I2Cx->SR1;
    (void)I2Cx->SR2;

    // Отправка 0x00 или 0x40
    status = i2c_wait_flag(I2Cx, &I2Cx->SR1, I2C_SR1_TXE, true);
    if (status != I2C_OK) goto error;

    I2Cx->DR = reg_byte;

    // Передача данных через DMA
    if (data != NULL && size > 0U) {
        
        if (I2Cx == I2C1 && size > I2C_DMA_THRESHOLD && i2c1_dma_sem != NULL &&
            xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {

            status = i2c_wait_flag(I2Cx, &I2Cx->SR1, I2C_SR1_TXE, true);
            if (status != I2C_OK) goto error;

            xSemaphoreTake(i2c1_dma_sem, 0);

            DMA1->HIFCR = DMA_HIFCR_CTCIF6 | DMA_HIFCR_CHTIF6 | DMA_HIFCR_CTEIF6 | DMA_HIFCR_CDMEIF6 | DMA_HIFCR_CFEIF6;
            DMA1_Stream6->M0AR = (uint32_t)data;
            DMA1_Stream6->NDTR = size;

            // Включаем DMA и бит LAST для корректного завершения последнего байта
            I2C1->CR2 |= (I2C_CR2_DMAEN | I2C_CR2_LAST);
            DMA1_Stream6->CR |= DMA_SxCR_EN;

            if (xSemaphoreTake(i2c1_dma_sem, pdMS_TO_TICKS(I2C_DMA_TIMEOUT_MS)) != pdTRUE) {
                I2C1->CR2 &= ~(I2C_CR2_DMAEN | I2C_CR2_LAST);
                DMA1_Stream6->CR &= ~DMA_SxCR_EN;
                status = I2C_ERR_TIMEOUT;
                goto error;
            }
            I2C1->CR2 &= ~I2C_CR2_LAST;
        } else {
            for (uint16_t i = 0; i < size; i++) {
                status = i2c_wait_flag(I2Cx, &I2Cx->SR1, I2C_SR1_TXE, true);
                if (status != I2C_OK) goto error;
                I2Cx->DR = data[i];
            }
        }
    }

    // Ждем уход последнего байта и подтверждение TXE и BTF
    status = i2c_wait_flag(I2Cx, &I2Cx->SR1, I2C_SR1_TXE, true);
    if (status != I2C_OK) goto error;

    status = i2c_wait_flag(I2Cx, &I2Cx->SR1, I2C_SR1_BTF, true);
    if (status != I2C_OK) goto error;

    // Останавливаем передачу
    I2Cx->CR1 |= I2C_CR1_STOP;
    return I2C_OK;

error:
    I2Cx->CR1 |= I2C_CR1_STOP;
    return status;
}

// Прерывание DMA1 Stream 6 для I2C1
void DMA1_Stream6_IRQHandler(void) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    if (DMA1->HISR & DMA_HISR_TCIF6) {
        DMA1->HIFCR = DMA_HIFCR_CTCIF6;
        I2C1->CR2 &= ~I2C_CR2_DMAEN; // Отключаем генерацию DMA-запросов

        if (i2c1_dma_sem != NULL) {
            xSemaphoreGiveFromISR(i2c1_dma_sem, &xHigherPriorityTaskWoken);
        }

        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}