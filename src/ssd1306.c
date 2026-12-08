/**
 * @file    ssd1306.c
 * @brief   Реализация драйвера OLED-дисплея SSD1306 по интерфейсу I2C.
 * @details Содержит конфигурационные константы адресации контроллера SSD1306,
 *          таблицу команд начальной настройки и функции передачи команд и графических данных.
 */

#include "ssd1306.h"
#include "I2C.h"
#include "framebuffer.h"
#include <stdint.h>

/** @defgroup SSD1306_Private_Defines Аппаратные и протокольные константы SSD1306
 * @{
 */
#define SSD1306_I2C_PORT        I2C1    /**< Аппаратный модуль I2C, к которому подключен дисплей */
#define SSD1306_I2C_ADDR        0x78U   /**< 8-битный адрес дисплея на шине I2C (7-битный адрес 0x3C << 1) */
#define SSD1306_PREFIX_CMD      0x00U   /**< Управляющий байт (Co = 0, D/C# = 0): последующие байты являются командами */
#define SSD1306_PREFIX_DATA     0x40U   /**< Управляющий байт (Co = 0, D/C# = 1): последующие байты являются данными для GDDRAM */
/** @} */

/**
 * @brief Таблица команд начальной инициализации контроллера SSD1306 (разрешение 128x64).
 * @details Переводится в исполнение за одну пакетную передачу I2C с управляющим префиксом @ref SSD1306_PREFIX_CMD.
 */
static const uint8_t Display_InitSequence[] = {
    0xAE,         /**< Display OFF: выключить панель на время настройки */
    0x20, 0x00,   /**< Set Memory Addressing Mode: 0x00 — горизонтальная адресация (автоинкремент по колонкам и страницам) */
    0x21, 0, 127, /**< Set Column Address: задать диапазон столбцов с 0 по 127 (ширина 128 пикселей) */
    0x22, 0, 7,   /**< Set Page Address: задать диапазон страниц с 0 по 7 (высота 8 страниц * 8 бит = 64 пикселя) */
    0xC8,         /**< Set COM Output Scan Direction: обратное сканирование строк (сверху вниз, COM[N-1] -> COM0) */
    0xA1,         /**< Set Segment Re-map: зеркалирование столбцов по горизонтали (слева направо, col 127 -> SEG0) */
    0xA6,         /**< Set Normal Display: прямой режим отображения (1 в памяти = светящийся пиксель) */
    0xA8, 0x3F,   /**< Set Multiplex Ratio: коэффициент мультиплексирования 64MUX (значение 63 = 0x3F) */
    0xD3, 0x00,   /**< Set Display Offset: вертикальный сдвиг экрана = 0 */
    0x40,         /**< Set Display Start Line: начальная строка развертки = 0 */
    0xD5, 0x80,   /**< Set Display Clock Divide Ratio / Oscillator Frequency: стандартная частота генератора (0x80) */
    0xD9, 0x22,   /**< Set Pre-charge Period: длительность фаз предзаряда (Phase 1 = 2 DCLK, Phase 2 = 2 DCLK) */
    0xDA, 0x12,   /**< Set COM Pins Hardware Configuration: альтернативная конфигурация выводов COM для 128x64 */
    0xDB, 0x20,   /**< Set VCOMH Deselect Level: уровень напряжения отсечки ~0.77 * VCC */
    0x81, 0x7F,   /**< Set Contrast Control: средний уровень контрастности (127 из 255) */
    0xA4,         /**< Entire Display ON: вывод содержимого видеопамяти GDDRAM (а не принудительная засветка) */
    0x8D, 0x14,   /**< Charge Pump Setting: 0x14 — разрешить внутренний повышающий преобразователь питания матрицы */
    0xAF          /**< Display ON: включить отображение */
};

i2c_status_t SSD1306_Init(void) {
    
    /* Очищаем локальный кадровый буфер перед отправкой настроек */
    FrameBuffer_Clear();

    /* Отправляем массив конфигурационных команд по шине I2C1 */
    return I2Cx_Write(SSD1306_I2C_PORT,
                      SSD1306_I2C_ADDR,
                      SSD1306_PREFIX_CMD,
                      Display_InitSequence,
                      sizeof(Display_InitSequence));
}

i2c_status_t SSD1306_Update(void) {

    /* Передаем весь кадровый буфер в видеопамять контроллера SSD1306 */
    return I2Cx_Write(SSD1306_I2C_PORT,
                      SSD1306_I2C_ADDR,
                      SSD1306_PREFIX_DATA,
                      FrameBuffer_GetBuffer(),
                      FrameBuffer_GetSize());
}
