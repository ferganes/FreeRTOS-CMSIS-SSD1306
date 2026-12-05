#ifndef SSD1306_H
#define SSD1306_H

#include "I2C.h"

/**
 * @brief Инициализация дисплея SSD1306 и очистка видеобуфера.
 * @return Статус выполнения транзакции I2C (I2C_OK при успехе).
 */
i2c_status_t SSD1306_Init(void);

/**
 * @brief Отправка всего видеобуфера (1024 байта) в дисплей.
 * @return Статус выполнения транзакции I2C (I2C_OK при успехе).
 */
i2c_status_t SSD1306_Update(void);

#endif