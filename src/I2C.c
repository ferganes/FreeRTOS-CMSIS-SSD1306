/**
 * @file    I2C.c
 * @brief   Реализация драйвера I2C для STM32F4 с поддержкой FreeRTOS и DMA.
 * @details Обеспечивает низкоуровневое управление шиной I2C в режиме Master Transmitter.
 *          Для I2C1 реализована гибридная отправка: через поллинг для малых объемов данных
 *          и через контроллер DMA1 (Stream 6, Channel 1) для больших массивов.
 */

#include "I2C.h"
#include "gpio.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"
#include <stdbool.h>
#include <stdint.h>

/** @defgroup I2C_Private_Defines Внутренние константы драйвера
 * @{
 */
#define I2C_WAIT_TIMEOUT    50000U  /**< Максимальное число итераций ожидания аппаратных флагов I2C */
#define I2C_DMA_THRESHOLD   4U      /**< Порог размера пакета (в байтах), выше которого для I2C1 задействуется DMA */
#define I2C_DMA_TIMEOUT_MS  500U    /**< Максимальное время ожидания завершения DMA-транзакции (в миллисекундах) */
/** @} */

/**
 * @brief Бинарный семафор FreeRTOS для синхронизации прерывания DMA1_Stream6 с вызывающей задачей.
 */
static SemaphoreHandle_t i2c1_dma_sem = NULL;

/**
 * @brief  Ожидает установки или сброса заданного бита в регистре статуса I2C.
 * @details Во время ожидания непрерывно контролирует возникновение аппаратных ошибок шины
 *          (NACK, BERR, ARLO) и отсчитывает программный таймаут.
 * 
 * @param[in,out] I2Cx     Указатель на структуру регистров периферии I2C.
 * @param[in]     reg      Указатель на проверяемый регистр (например, @c &I2Cx->SR1 или @c &I2Cx->SR2).
 * @param[in]     mask     Битовая маска проверяемого флага.
 * @param[in]     wait_set @c true — ждать установки флага в 1; @c false — ждать сброса флага в 0.
 * 
 * @return @c I2C_OK, если флаг принял ожидаемое состояние, иначе соответствующий код ошибки @ref i2c_status_t.
 */
static i2c_status_t i2c_wait_flag(I2C_TypeDef *I2Cx, volatile uint32_t *reg, uint32_t mask, bool wait_set) {

    volatile uint32_t timeout = I2C_WAIT_TIMEOUT;

    while (((*reg & mask) != 0U) != wait_set) {
        /* Проверка отсутствия подтверждения (NACK) */
        if (I2Cx->SR1 & I2C_SR1_AF) {
            I2Cx->SR1 &= ~I2C_SR1_AF;
            return I2C_ERR_NACK;
        }
        /* Проверка ошибки шины (BERR) или потери арбитража (ARLO) */
        if (I2Cx->SR1 & (I2C_SR1_BERR | I2C_SR1_ARLO)) {
            I2Cx->SR1 &= ~(I2C_SR1_BERR | I2C_SR1_ARLO);
            return I2C_ERR_BUS;
        }
        /* Проверка истечения таймаута */
        if (--timeout == 0U) {
            return I2C_ERR_TIMEOUT;
        }
    }
    return I2C_OK;
}

/**
 * @brief  Инициализирует поток DMA1 Stream 6 (Channel 1) для обслуживания передатчика I2C1_TX.
 * @details Создает бинарный семафор синхронизации (если еще не создан), настраивает направление
 *          передачи Memory-to-Peripheral, инкремент адреса памяти, прерывание по завершению
 *          и регистрирует вектор в контроллере NVIC с приоритетом 5 (совместимым с API FreeRTOS).
 * 
 * @note Предполагается, что тактирование @c DMA1 в регистре @c RCC->AHB1ENR уже включено.
 */
static void i2c1_dma_init(void) {

    if (i2c1_dma_sem == NULL) {
        i2c1_dma_sem = xSemaphoreCreateBinary();
    }

    /* Отключаем поток перед настройкой и ждем его полной остановки */
    DMA1_Stream6->CR &= ~DMA_SxCR_EN;
    while (DMA1_Stream6->CR & DMA_SxCR_EN);

    /* Сбрасываем все флаги прерываний для Stream 6 */
    DMA1->HIFCR = DMA_HIFCR_CTCIF6 | DMA_HIFCR_CHTIF6 | DMA_HIFCR_CTEIF6 | DMA_HIFCR_CDMEIF6 | DMA_HIFCR_CFEIF6;

    /* Указываем регистр данных I2C1 в качестве приемника периферии */
    DMA1_Stream6->PAR = (uint32_t)&(I2C1->DR);

    /* Настройка конфигурации: Канал 1 (I2C1_TX), Память -> Периферия, инкремент памяти, прерывание TCIE */
    DMA1_Stream6->CR  = (1U << DMA_SxCR_CHSEL_Pos) |
                        DMA_SxCR_DIR_0             |
                        DMA_SxCR_MINC              |
                        DMA_SxCR_TCIE;

    /* Приоритет 5 должен быть >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY в FreeRTOSConfig.h */
    NVIC_SetPriority(DMA1_Stream6_IRQn, 5);
    NVIC_EnableIRQ(DMA1_Stream6_IRQn);
}

void I2Cx_init(I2C_TypeDef *I2Cx, i2c_speed_t speed) {

    /* Вычисляем текущую частоту шины APB1 на основе делителя PPRE1 */
    uint32_t ppre1 = (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
    uint32_t apb1_clk = SystemCoreClock;

    if (ppre1 >= 4U) {
        apb1_clk = SystemCoreClock >> (ppre1 - 3U);
    }
    uint32_t apb1_mhz = apb1_clk / 1000000U;

    /* Выключаем периферию и выполняем программный сброс для очистки зависших состояний */
    I2Cx->CR1 &= ~I2C_CR1_PE;
    I2Cx->CR1 |=  I2C_CR1_SWRST;
    I2Cx->CR1 &= ~I2C_CR1_SWRST;

    /* Задаем частоту тактирования периферии в МГц */
    I2Cx->CR2 &= ~I2C_CR2_FREQ;
    I2Cx->CR2 |= (apb1_mhz & I2C_CR2_FREQ);

    /* Сбрасываем настройки делителя частоты и режима */
    I2Cx->CCR &= ~(I2C_CCR_CCR | I2C_CCR_DUTY | I2C_CCR_FS);

    if (speed == FAST_MODE) {
        /* Расчет для Fast Mode (400 кГц) при скважности T_low/T_high = 2 (DUTY = 0) */
        uint32_t ccr = apb1_clk / (3U * 400000U);
        if (ccr < 1U) ccr = 1U;
        I2Cx->CCR |= I2C_CCR_FS | (ccr & I2C_CCR_CCR);
        /* Максимальное время нарастания фронта в Fast Mode — 300 нс */
        I2Cx->TRISE = ((apb1_mhz * 300U) / 1000U) + 1U;
    } else {
        /* Расчет для Standard Mode (100 кГц) */
        uint32_t ccr = apb1_clk / (2U * 100000U);
        if (ccr < 4U) ccr = 4U;
        I2Cx->CCR |= (ccr & I2C_CCR_CCR);
        /* Максимальное время нарастания фронта в Standard Mode — 1000 нс */
        I2Cx->TRISE = apb1_mhz + 1U;
    }

    /* Включаем модуль I2C */
    I2Cx->CR1 |= I2C_CR1_PE;

    /* Если инициализируется I2C1 — настраиваем его DMA-поток */
    if (I2Cx == I2C1) {
        i2c1_dma_init();
    }
}

i2c_status_t I2Cx_Write(I2C_TypeDef *I2Cx, uint8_t dev_addr, uint8_t reg_byte, const uint8_t *data, uint16_t size) {
    
    i2c_status_t status;

    /* 1. Ожидаем освобождения шины (сброса флага BUSY) */
    if (i2c_wait_flag(I2Cx, &I2Cx->SR2, I2C_SR2_BUSY, false) != I2C_OK) {
        return I2C_ERR_BUSY;
    }

    /* 2. Генерируем условие START и ждем подтверждения (флаг SB) */
    I2Cx->CR1 |= I2C_CR1_START;
    status = i2c_wait_flag(I2Cx, &I2Cx->SR1, I2C_SR1_SB, true);
    if (status != I2C_OK) goto error;

    /* 3. Отправляем адрес ведомого устройства с битом записи (R/W = 0) */
    I2Cx->DR = (uint8_t)(dev_addr & ~0x01U);

    status = i2c_wait_flag(I2Cx, &I2Cx->SR1, I2C_SR1_ADDR, true);
    if (status != I2C_OK) goto error;

    /* Аппаратный сброс флага ADDR последовательным чтением SR1 и SR2 */
    (void)I2Cx->SR1;
    (void)I2Cx->SR2;

    /* 4. Отправляем первый байт (адрес регистра или управляющий префикс) */
    status = i2c_wait_flag(I2Cx, &I2Cx->SR1, I2C_SR1_TXE, true);
    if (status != I2C_OK) goto error;

    I2Cx->DR = reg_byte;

    /* 5. Передача основного массива данных (через DMA или программный поллинг) */
    if (data != NULL && size > 0U) {
        
        /* Условия использования DMA: модуль I2C1, размер выше порога и запущенный планировщик FreeRTOS */
        if (I2Cx == I2C1 && size > I2C_DMA_THRESHOLD && i2c1_dma_sem != NULL &&
            xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {

            status = i2c_wait_flag(I2Cx, &I2Cx->SR1, I2C_SR1_TXE, true);
            if (status != I2C_OK) goto error;

            /* Гарантированно очищаем семафор перед запуском новой транзакции */
            xSemaphoreTake(i2c1_dma_sem, 0);

            /* Настраиваем адрес источника и количество байт в потоке DMA */
            DMA1->HIFCR = DMA_HIFCR_CTCIF6 | DMA_HIFCR_CHTIF6 | DMA_HIFCR_CTEIF6 | DMA_HIFCR_CDMEIF6 | DMA_HIFCR_CFEIF6;
            DMA1_Stream6->M0AR = (uint32_t)data;
            DMA1_Stream6->NDTR = size;

            /* Разрешаем запросы DMA от I2C1 и активируем поток */
            I2C1->CR2 |= (I2C_CR2_DMAEN | I2C_CR2_LAST);
            DMA1_Stream6->CR |= DMA_SxCR_EN;

            /* Блокируем текущую задачу на семафоре до завершения работы DMA */
            if (xSemaphoreTake(i2c1_dma_sem, pdMS_TO_TICKS(I2C_DMA_TIMEOUT_MS)) != pdTRUE) {
                /* Аварийная остановка DMA при превышении таймаута */
                I2C1->CR2 &= ~(I2C_CR2_DMAEN | I2C_CR2_LAST);
                DMA1_Stream6->CR &= ~DMA_SxCR_EN;
                status = I2C_ERR_TIMEOUT;
                goto error;
            }
            I2C1->CR2 &= ~I2C_CR2_LAST;
        } else {
            /* Побайтовая отправка в режиме опроса флага TXE */
            for (uint16_t i = 0; i < size; i++) {
                status = i2c_wait_flag(I2Cx, &I2Cx->SR1, I2C_SR1_TXE, true);
                if (status != I2C_OK) goto error;
                I2Cx->DR = data[i];
            }
        }
    }

    /* 6. Ожидаем опустошения регистра данных (TXE) и сдвигового регистра (BTF) */
    status = i2c_wait_flag(I2Cx, &I2Cx->SR1, I2C_SR1_TXE, true);
    if (status != I2C_OK) goto error;

    status = i2c_wait_flag(I2Cx, &I2Cx->SR1, I2C_SR1_BTF, true);
    if (status != I2C_OK) goto error;

    /* 7. Формируем условие STOP для завершения транзакции */
    I2Cx->CR1 |= I2C_CR1_STOP;
    return I2C_OK;

error:
    /* Освобождаем шину условием STOP при возникновении любой ошибки */
    I2Cx->CR1 |= I2C_CR1_STOP;
    return status;
}

/**
 * @brief  Обработчик прерывания потока DMA1 Stream 6 (I2C1_TX).
 * @details Срабатывает по завершении передачи всех байт из памяти в регистр @c I2C1->DR
 *          (флаг @c TCIF6). Отключает генерацию DMA-запросов в I2C1 и отдает семафор
 *          ожидающей задаче FreeRTOS.
 */
void DMA1_Stream6_IRQHandler(void) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    /* Проверяем флаг завершения передачи (Transfer Complete) для Stream 6 */
    if (DMA1->HISR & DMA_HISR_TCIF6) {
        /* Сбрасываем флаг прерывания */
        DMA1->HIFCR = DMA_HIFCR_CTCIF6;
        
        /* Отключаем генерацию DMA-запросов со стороны I2C1 */
        I2C1->CR2 &= ~I2C_CR2_DMAEN;

        /* Разблокируем задачу, ожидающую окончания передачи */
        if (i2c1_dma_sem != NULL) {
            xSemaphoreGiveFromISR(i2c1_dma_sem, &xHigherPriorityTaskWoken);
        }

        /* Переключаем контекст, если разблокированная задача имеет более высокий приоритет */
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}