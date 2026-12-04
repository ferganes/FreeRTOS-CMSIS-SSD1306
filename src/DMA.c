#include "stm32f4xx.h"
#include "FreeRTOS.h"
#include "task.h"
#include "dma.h"
#include "framebuffer.h"
#include "tasks.h" 

// Настройка DMA1 Stream 6 (I2C1_TX -> Channel 1)
void DMA_init(void) {

    // Отключаем стрим перед настройкой и ждем подтверждения отключения
    DMA1_Stream6->CR &= ~DMA_SxCR_EN; 
    while (DMA1_Stream6->CR & DMA_SxCR_EN);

    // Сбрасываем флаги прерываний Stream 6 перед запуском
    DMA1->HIFCR = DMA_HIFCR_CTCIF6 | DMA_HIFCR_CHTIF6 | DMA_HIFCR_CTEIF6 | DMA_HIFCR_CDMEIF6 | DMA_HIFCR_CFEIF6;

    // Настройка адресов: память -> регистр данных I2C1
    DMA1_Stream6->PAR  = (uint32_t)&(I2C1->DR);       
    DMA1_Stream6->M0AR = (uint32_t)FrameBuffer_GetBuffer(); 

    // Конфигурация потока: Channel 1, Memory-to-Peripheral, инкремент памяти, прерывание по завершению
    DMA1_Stream6->CR = (1U << DMA_SxCR_CHSEL_Pos) | // Channel 1
                       DMA_SxCR_DIR_0             | // Memory-to-peripheral
                       DMA_SxCR_MINC              | // Инкремент адреса памяти
                       DMA_SxCR_TCIE;               // Прерывание по завершению (Transfer Complete)

    // Настройка и включение прерывания в NVIC
    NVIC_SetPriority(DMA1_Stream6_IRQn, 5);
    NVIC_EnableIRQ(DMA1_Stream6_IRQn);
}

//------------------// Хендлер прерывания DMA //------------------//

void DMA1_Stream6_IRQHandler(void) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    // Проверяем флаг завершения передачи (Transfer Complete) для Stream 6
    if (DMA1->HISR & DMA_HISR_TCIF6) {
        DMA1->HIFCR = DMA_HIFCR_CTCIF6; // Сбрасываем флаг завершения DMA
        I2C1->CR2 &= ~I2C_CR2_DMAEN;    // Отключаем генерацию DMA-запросов со стороны I2C1 (по RM0368)

        // Будим задачу обновления дисплея
        if (DisplayUpdateTaskHandle != NULL) {
            vTaskNotifyGiveFromISR(DisplayUpdateTaskHandle, &xHigherPriorityTaskWoken);
        }

        portYIELD_FROM_ISR(xHigherPriorityTaskWoken); // Переключаем контекст при необходимости
    }
}
