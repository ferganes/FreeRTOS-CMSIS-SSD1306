#include "I2C.h"
#include <stdbool.h>
#include <stdint.h>
#include "gpio.h"

/**
 * @brief Максимальное количество итераций цикла при ожидании аппаратных флагов I2C.
 */
#define I2C_WAIT_TIMEOUT 10000

/**
 * @brief Описание допустимой аппаратной привязки пина GPIO к модулю I2C.
 */
typedef struct {
    GPIO_TypeDef *port;     ///< Указатель на порт GPIO
    uint8_t pin;            ///< Номер пина (0..15)
    uint8_t af;             ///< Номер альтернативной функции (AF4 или AF9)
} I2C_PinConfig_t;

/**
 * @brief Таблица поддерживаемых пинов I2C1, I2C2, I2C3 для микроконтроллера STM32F401CC.
 */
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

/**
 * @brief Ожидание установки заданного аппаратного бита в регистре статуса I2C.
 * @note  При истечении таймаута принудительно формирует условие STOP для освобождения шины.
 * @param I2Cx       Указатель на периферийный модуль I2C.
 * @param reg        Указатель на проверяемый регистр статуса (SR1 или SR2).
 * @param bit_define Битовая маска ожидаемого флага.
 * @param err_code   Код ошибки, возвращаемый при истечении таймаута.
 * @return I2C_OK при успешной установке флага или err_code при таймауте.
 */
static i2c_status_t i2c_wait_flag_set(I2C_TypeDef *I2Cx, volatile uint32_t *reg, uint32_t bit_define, i2c_status_t err_code) {
    volatile uint32_t timeout = I2C_WAIT_TIMEOUT;

    while ((*reg & bit_define) == 0) {
        timeout--;
        if (timeout == 0) {
            I2Cx->CR1 |= I2C_CR1_STOP;
            return err_code;
        }
    }
    return I2C_OK;
}

/**
 * @brief Ожидание сброса (очистки) заданного аппаратного бита в регистре статуса I2C.
 * @param reg        Указатель на проверяемый регистр статуса (SR1 или SR2).
 * @param bit_define Битовая маска отслеживаемого флага.
 * @param err_code   Код ошибки, возвращаемый при истечении таймаута.
 * @return I2C_OK при сбросе флага или err_code при таймауте.
 */
static i2c_status_t i2c_wait_flag_clear(volatile uint32_t *reg, uint32_t bit_define, i2c_status_t err_code) {
    volatile uint32_t timeout = I2C_WAIT_TIMEOUT;

    while ((*reg & bit_define) != 0) {
        timeout--;
        if (timeout == 0) {            
            return err_code;
        }
    }    
    return I2C_OK;
}

/**
 * @brief Настройка пина GPIO для работы в режиме альтернативной функции I2C.
 * @note  Проверяет переданный порт и пин по таблице allowed_i2c_pins и конфигурирует
 *        линию как Open-Drain с подтяжкой Pull-Up.
 * @param GPIOx Указатель на порт GPIO.
 * @param pin   Номер пина (0..15).
 * @return true при успешной инициализации, false если пин не относится к I2C.
 */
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

/**
 * @brief Инициализация периферийного модуля I2C и расчет таймингов шины.
 * @note  Выполняет программный сброс модуля, определяет частоту шины APB1 из RCC->CFGR
 *        и настраивает регистры CR2, CCR и TRISE под выбранную скорость.
 * @param I2Cx  Указатель на периферийный модуль I2C.
 * @param speed Режим скорости шины (STANDART_MODE или FAST_MODE).
 */
void I2Cx_init(I2C_TypeDef *I2Cx, i2c_speed_t speed) {
    // Вычисление текущей тактовой частоты шины APB1 на основе делителя PPRE1
    uint32_t ppre1 = (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
    uint32_t apb1_clk = SystemCoreClock;
    if (ppre1 >= 4U) {
        apb1_clk = SystemCoreClock >> (ppre1 - 3U); // Деление на 2, 4, 8 или 16
    }
    uint32_t apb1_mhz = apb1_clk / 1000000U;

    // Программный сброс модуля I2C для очистки зависших состояний
    I2Cx->CR1 &= ~I2C_CR1_PE;
    I2Cx->CR1 |=  I2C_CR1_SWRST;
    I2Cx->CR1 &= ~I2C_CR1_SWRST;

    // 3. Запись частоты шины APB1 в МГц (допустимый диапазон: 2..50 МГц)
    I2Cx->CR2 &= ~I2C_CR2_FREQ;
    I2Cx->CR2 |= (apb1_mhz & I2C_CR2_FREQ);

    // Очистка предыдущих настроек делителя тактирования и режима работы
    I2Cx->CCR &= ~(I2C_CCR_CCR | I2C_CCR_DUTY | I2C_CCR_FS);

    // Расчет регистров CCR (частота SCL) и TRISE (макс. время нарастания фронта)
    if (speed == FAST_MODE) {
        // Fast Mode (400 кГц, скважность DUTY = 0 -> T_high / T_low = 1/2): CCR = F_APB1 / (3 * 400000)
        uint32_t ccr = apb1_clk / (3U * 400000U);
        if (ccr < 1U) {
            ccr = 1U;
        }
        I2Cx->CCR |= I2C_CCR_FS | (ccr & I2C_CCR_CCR);

        // Максимальное время фронта для Fast Mode = 300 нс: TRISE = (F_APB1_MHz * 300 / 1000) + 1
        I2Cx->TRISE = ((apb1_mhz * 300U) / 1000U) + 1U;
    } else {
        // Standard Mode (100 кГц): CCR = F_APB1 / (2 * 100000)
        uint32_t ccr = apb1_clk / (2U * 100000U);
        if (ccr < 4U) {
            ccr = 4U;
        }
        I2Cx->CCR |= (ccr & I2C_CCR_CCR);

        // Максимальное время фронта для Standard Mode = 1000 нс: TRISE = F_APB1_MHz + 1
        I2Cx->TRISE = apb1_mhz + 1U;
    }

    // Включение модуля I2C
    I2Cx->CR1 |= I2C_CR1_PE;
}

/**
 * @brief Начало передачи данных по шине I2C: проверка шины, START, адресация и отправка регистра.
 * @note  В процессе адресации отслеживается флаг Acknowledge Failure (AF) для оперативного
 *        обнаружения отсутствия отклика (NACK) от ведомого устройства.
 * @param I2Cx        Указатель на периферийный модуль I2C.
 * @param device_addr 8-битный адрес ведомого устройства (с битом направления R/W).
 * @param reg_byte    Байт адреса регистра или управляющий префикс.
 * @return Статус выполнения операции из перечисления i2c_status_t.
 */
i2c_status_t I2Cx_StartTransfer(I2C_TypeDef *I2Cx, uint8_t device_addr, uint8_t reg_byte) {
    i2c_status_t status = I2C_OK;
    
    // Ожидание освобождения линий SDA и SCL
    status = i2c_wait_flag_clear(&I2Cx->SR2, I2C_SR2_BUSY, I2C_ERR_BUSY_TIMEOUT);
    if (status != I2C_OK) return status;

    // Генерация условия START и ожидание перехода модуля в режим Master (флаг SB)
    I2Cx->CR1 |= I2C_CR1_START;
    status = i2c_wait_flag_set(I2Cx, &I2Cx->SR1, I2C_SR1_SB, I2C_ERR_START_TIMEOUT);
    if (status != I2C_OK) return status;

    // Передача 8-битного адреса ведомого устройства
    I2Cx->DR = device_addr;

    // Ожидание подтверждения адреса (флаг ADDR) с перехватом ошибки NACK (флаг AF)
    volatile uint32_t timeout = I2C_WAIT_TIMEOUT;
    while (!(I2Cx->SR1 & I2C_SR1_ADDR)) {
        if (I2Cx->SR1 & I2C_SR1_AF) {
            I2Cx->SR1 &= ~I2C_SR1_AF;  // Сбрасываем аппаратный флаг ошибки подтверждения
            I2Cx->CR1 |= I2C_CR1_STOP; // Освобождаем шину через STOP
            return I2C_ERR_NACK;
        }
        if (--timeout == 0) {
            I2Cx->CR1 |= I2C_CR1_STOP;
            return I2C_ERR_ADDR_TIMEOUT;
        }
    }

    // Аппаратная последовательность сброса флага ADDR (последовательное чтение SR1 и SR2)
    (void)I2Cx->SR1; 
    (void)I2Cx->SR2;

    // Ожидание готовности сдвигового регистра (TXE) и отправка байта регистра
    status = i2c_wait_flag_set(I2Cx, &I2Cx->SR1, I2C_SR1_TXE, I2C_ERR_TXE_REG_TIMEOUT);
    if (status != I2C_OK) return status;

    I2Cx->DR = reg_byte;

    // Ожидание перемещения байта регистра из DR в сдвиговый регистр
    status = i2c_wait_flag_set(I2Cx, &I2Cx->SR1, I2C_SR1_TXE, I2C_ERR_TXE_DATA_TIMEOUT);
    if (status != I2C_OK) return status;

    return I2C_OK;
}

/**
 * @brief Корректное завершение активной транзакции на шине I2C.
 * @note  Дожидается опустошения буфера передачи (TXE) и полного физического сдвига
 *        последнего бита на линию (BTF) перед генерацией условия STOP.
 * @param I2Cx Указатель на периферийный модуль I2C.
 * @return Статус выполнения операции из перечисления i2c_status_t.
 */
i2c_status_t I2Cx_StopTransfer(I2C_TypeDef *I2Cx) {
    i2c_status_t status = I2C_OK;

    // Ожидание освобождения буфера данных DR
    status = i2c_wait_flag_set(I2Cx, &I2Cx->SR1, I2C_SR1_TXE, I2C_ERR_TXE_STOP_TIMEOUT);
    if (status != I2C_OK) return status;

    // Ожидание завершения передачи последнего байта на физической линии (Byte Transfer Finished)
    status = i2c_wait_flag_set(I2Cx, &I2Cx->SR1, I2C_SR1_BTF, I2C_ERR_BTF_TIMEOUT);
    if (status != I2C_OK) return status;

    // Генерация условия STOP
    I2Cx->CR1 |= I2C_CR1_STOP;

    return I2C_OK;
}

/**
 * @brief Отправка однобайтовой команды (значения) в конкретный регистр ведомого устройства.
 * @param I2Cx        Указатель на периферийный модуль I2C.
 * @param device_addr 8-битный адрес ведомого устройства на шине.
 * @param reg_byte    Адрес целевого регистра или префикс команды.
 * @param cmd         Байт данных для записи.
 * @return Статус выполнения операции из перечисления i2c_status_t.
 */
i2c_status_t I2Cx_SendCmd(I2C_TypeDef *I2Cx, uint8_t device_addr, uint8_t reg_byte, uint8_t cmd) {
    // Открытие транзакции и отправка адреса регистра
    i2c_status_t status = I2Cx_StartTransfer(I2Cx, device_addr, reg_byte);    
    if (status != I2C_OK) {
        return status;
    }
    
    // Запись байта данных в регистр передачи
    I2Cx->DR = cmd;

    // Ожидание завершения передачи и закрытие транзакции
    return I2Cx_StopTransfer(I2Cx);
}
