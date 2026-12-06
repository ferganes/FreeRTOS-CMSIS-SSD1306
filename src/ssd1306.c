#include "ssd1306.h"
#include "I2C.h"
#include "framebuffer.h"
#include <stdint.h>

#define SSD1306_I2C_PORT        I2C1
#define SSD1306_I2C_ADDR        0x78U
#define SSD1306_PREFIX_CMD      0x00U
#define SSD1306_PREFIX_DATA     0x40U

// Последовательность инициализации дисплея SSD1306
static const uint8_t Display_InitSequence[] = {
    0xAE,         // Выключить дисплей
    0x20, 0x00,   // Horizontal Addressing Mode
    0x21, 0, 127, // Границы колонок: 0..127
    0x22, 0, 7,   // Границы страниц: 0..7
    0xC8,         // COM Output Scan Direction (верх/низ)
    0xA1,         // Segment Remap (лево/право)
    0xA6,         // Нормальное отображение (не инверсное)
    0xA8, 0x3F,   // Высота экрана 64 пикселя (63)
    0xD3, 0x00,   // Display Offset: 0
    0x40,         // Display Start Line: 0
    0xD5, 0x80,   // Display Clock Divide Ratio
    0xD9, 0x22,   // Pre-charge Period
    0xDA, 0x12,   // Alternative COM Pin Config
    0xDB, 0x20,   // VCOMH Deselect Level
    0x81, 0x7F,   // Яркость (Contrast: 127)
    0xA4,         // Выводить данные из GDDRAM
    0x8D, 0x14,   // Включить Charge Pump
    0xAF          // Включить дисплей
};

i2c_status_t SSD1306_Init(void) {

    FrameBuffer_Clear();

    // Отправляем массив инициализации весь и сразу
    return I2Cx_Write(SSD1306_I2C_PORT,
                      SSD1306_I2C_ADDR,
                      SSD1306_PREFIX_CMD,
                      Display_InitSequence,
                      sizeof(Display_InitSequence));
}

i2c_status_t SSD1306_Update(void) {

    return I2Cx_Write(SSD1306_I2C_PORT,
                      SSD1306_I2C_ADDR,
                      SSD1306_PREFIX_DATA,
                      FrameBuffer_GetBuffer(),
                      FrameBuffer_GetSize());
}