#include <stdio.h>  
#include <stdint.h>
#include <stdbool.h>

#include "stm32f4xx.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include "tasks.h"
#include "framebuffer.h"
#include "I2C.h"
#include "hc_sr04.h"
#include "gpio.h" 

#define MEDIAN_WINDOW_SIZE 5U // количество измерений для расчета медианного значения

TaskHandle_t HeartBeatHandle = NULL;
TaskHandle_t DisplayUpdateTaskHandle = NULL;
TaskHandle_t HC_SR04_Task = NULL;

// вывод частоты МК на дисплей
TaskHandle_t SysInfoTaskHandle = NULL;

QueueHandle_t DisplayQueueHandle = NULL;
QueueHandle_t I2C_ErrorQueueHandle = NULL;

SemaphoreHandle_t I2C1_MutexHandle = NULL;


// Медианный фильтр на 5 элемента (убирает одиночные скачки на 2м+)
static uint32_t MedianFilter(uint32_t new_val){

    static uint32_t buf[MEDIAN_WINDOW_SIZE] = {0};
    static uint8_t idx = 0;
    static uint8_t count = 0;

    // Записываем новое значение в кольцевой буфер
    buf[idx] = new_val;
    idx = (idx + 1U) % MEDIAN_WINDOW_SIZE;
    if (count < MEDIAN_WINDOW_SIZE){
        count++;
    }

    // Копируем во временный массив для сортировки
    uint32_t sorted[MEDIAN_WINDOW_SIZE];

    for (uint8_t i = 0; i < count; i++){
        sorted[i] = buf[i];
    }

    // Сортировка вставками
    for (uint8_t i = 1; i < count; i++){

        uint32_t key = sorted[i];
        int8_t j = i - 1;
        while (j >= 0 && sorted[j] > key) {
            sorted[j + 1] = sorted[j];
            j--;
        }
        sorted[j + 1] = key;
    }

    // Возвращаем центральный элемент отсортированного массива
    return sorted[count / 2U];
}



void Tasks_Create(void){

    // Хендлер очереди на 5 элементов, размер каждого элемента — размер указателя (4 байта)  
    DisplayQueueHandle = xQueueCreate(5, sizeof(display_msg_t));

    // Хендлер очереди ошибок на 1 элемент
    I2C_ErrorQueueHandle = xQueueCreate(1, sizeof(i2c_status_t));

    I2C1_MutexHandle = xSemaphoreCreateMutex();

    xTaskCreate(vHeartBeatTask, "HeartBeatTask", 128, NULL,
                tskIDLE_PRIORITY + 1, &HeartBeatHandle);

    xTaskCreate(vDisplayUpdateTask, "DisplayUpdateTask", 128, NULL,
                tskIDLE_PRIORITY + 1, &DisplayUpdateTaskHandle);
    
    xTaskCreate(vHC_SR04_Task, "HC_SR04_Task", 512, NULL,
            tskIDLE_PRIORITY + 2, &HC_SR04_Task);

    xTaskCreate(vSysInfoTask, "SysInfoTask", 256, NULL,
        tskIDLE_PRIORITY + 1, &SysInfoTaskHandle);
}

// Таска HeartBeat паттерна контроля работы МК и состояния шины I2C
void vHeartBeatTask(void *argument){
    
    i2c_status_t error_code = I2C_OK;

    // Текущее состояние шины I2C
    i2c_status_t last_error = I2C_OK;

    // Выключаем встроенный светодиод PC13
    GPIOC->BSRR = GPIO_BSRR_BS13;

    while (1) {
        // Проверяем очередь ошибок.
        // Если прилетела новая ошибка, обновляем last_error
        if (xQueueReceive(I2C_ErrorQueueHandle, &error_code, 0) == pdPASS) {
            last_error = error_code;
        }
        
        // Циклический показ ошибок шины I2C
        if (last_error > I2C_OK && last_error < I2C_ERR_MAX_ERR_NUM) {
            
            // Бесконечно повторяем серии вспышек, пока last_error не изменится
            for (uint8_t i = 0; i < last_error; i++) {
                GPIOC->BSRR = GPIO_BSRR_BR13;
                // Длительность вспышки
                vTaskDelay(pdMS_TO_TICKS(200));
                GPIOC->BSRR = GPIO_BSRR_BS13;
                // Пауза между сериями вспышек
                vTaskDelay(pdMS_TO_TICKS(700)); 
            }

            // Пауза между сериями вспышек при ошибке
            vTaskDelay(pdMS_TO_TICKS(3000));
            
        } else {            
            // Ошибок нет, работает Heartbeat каждые 10мс
            GPIOC->BSRR = GPIO_BSRR_BR13;   
            vTaskDelay(pdMS_TO_TICKS(10));  
            GPIOC->BSRR = GPIO_BSRR_BS13;   
            
            // Пауза Heartbeat в 2000мс
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
    }     
}

// Таска обновления дисплея с автоматическим аппаратным восстановлением шины
void vDisplayUpdateTask(void *argument){
    
    FrameBuffer_Clear();

    display_msg_t msg;
    
    while(1){       

        if (xQueueReceive(DisplayQueueHandle, &msg, portMAX_DELAY) == pdPASS) {

            do {
                FrameBuffer_WriteString(FrameBuffer_GetBuffer(), msg.text, msg.x, msg.page);
            } while (xQueueReceive(DisplayQueueHandle, &msg, 0) == pdPASS);

            xSemaphoreTake(I2C1_MutexHandle, portMAX_DELAY);

            uint8_t status = I2Cx_StartTransfer(I2C1, 0x78, 0x40); 

            // Успешная пересылка данных по DMA
            if (status == I2C_OK){

                DMA1->HIFCR = DMA_HIFCR_CTCIF6 | DMA_HIFCR_CHTIF6 | DMA_HIFCR_CTEIF6 | DMA_HIFCR_CDMEIF6 | DMA_HIFCR_CFEIF6;
                DMA1_Stream6->NDTR = FrameBuffer_GetSize();
                I2C1->CR2 |= I2C_CR2_DMAEN;   
                DMA1_Stream6->CR |= DMA_SxCR_EN;

                bool is_BTF_received = (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500)) > 0);

                if (is_BTF_received) {
                    // Прерывание DMA пришло штатно, останавливаем шину I2C
                    status = I2Cx_StopTransfer(I2C1);
                } else {
                    // Error code I2C_ERR_BTF_TIMEOUT, не пришел BTF
                    status = I2C_ERR_BTF_TIMEOUT; 
                }

                // Отключаем стрим DMA
                I2C1->CR2 &= ~I2C_CR2_DMAEN;
                DMA1_Stream6->CR &= ~DMA_SxCR_EN;
            }

            // Ошибка при передаче данных DMA
            if (status != I2C_OK){                    
                
                xQueueOverwrite(I2C_ErrorQueueHandle, &status);  
                
                // Сброс и переинициализация I2C
                I2C1->CR1 |= I2C_CR1_SWRST;   
                I2C1->CR1 &= ~I2C_CR1_SWRST;  
                I2Cx_init(I2C1);              
                
                xSemaphoreGive(I2C1_MutexHandle);

                // Принудительно переводим в Blocked, чтобы освободить планировщик, и не стучаться в упавшую шину I2C
                vTaskDelay(pdMS_TO_TICKS(500));

                continue;         
                              
                } else {

                // Сброс ошибки при восстановлении шины I2C, пишем 0 в очередь ошибок. Таска на следующей итерации, увидит статус 0 и перезапишет last_error.
                // Контроллер переключается в успешный HeartBeat
                uint8_t clear_err = I2C_OK; //0
                xQueueOverwrite(I2C_ErrorQueueHandle, &clear_err); 
            }

            xSemaphoreGive(I2C1_MutexHandle);
        }
    }
}

// Таска опроса ультразвукового дальномера HC-SR04 (PA0 -> Trig, PA1 -> Echo)
void vHC_SR04_Task(void *argument) {
 
    display_msg_t msg = { .x = 0, .page = 2 };
    display_msg_t t = { .x = 0, .page = 4 };

    uint32_t dist_mm = 0;

    vTaskDelay(pdMS_TO_TICKS(100));

    while (1) {

        hc_sr04_status_t status = HC_SR04_MeasureMM(&dist_mm);

        if (status == HC_SR04_OK) {

            uint32_t filtered_mm = MedianFilter(dist_mm);
            snprintf(msg.text, sizeof(msg.text), "Dist: %4lu mm       ", filtered_mm);


            if (filtered_mm > 350 && filtered_mm < 1300){

                GPIO_SetPin(GPIOB, 5);                
                snprintf(t.text, sizeof(t.text), "Start");

            } else {
                GPIO_ResetPin(GPIOB, 5);
            }           


        } else if (status == HC_SR04_ERR_OUT_OF_RANGE) {
            snprintf(msg.text, sizeof(msg.text), "Dist: Out of range  ");
            GPIO_ResetPin(GPIOB, 5);
            snprintf(t.text, sizeof(t.text), "                    ");

        } else {
            snprintf(msg.text, sizeof(msg.text), "HC-SR04: Timeout    ");
            GPIO_ResetPin(GPIOB, 5);
            snprintf(t.text, sizeof(t.text), "                    ");
        }

        xQueueSend(DisplayQueueHandle, &msg, portMAX_DELAY);
        xQueueSend(DisplayQueueHandle, &t, portMAX_DELAY);
        
        // Пауза между замерами для затухания эха
        vTaskDelay(pdMS_TO_TICKS(75));
    }
}

// Выводит частоту системы и шины на дисплей
void vSysInfoTask(void *argument){

    display_msg_t msg = { .x = 0, .page = 0 };

    // Пересчитываем частоту ядра из регистров RCC
    SystemCoreClockUpdate();

    uint32_t sys_mhz = SystemCoreClock / 1000000U;

    // Вычисляем частоту шины APB1
    uint32_t ppre1 = (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
    uint32_t apb1_clk = SystemCoreClock;

    if (ppre1 >= 4U) {
        apb1_clk = SystemCoreClock >> (ppre1 - 3U);
    }
    uint32_t apb1_mhz = apb1_clk / 1000000U;

    while (1) {
        snprintf(msg.text, sizeof(msg.text), "SYS:%luM APB1:%luM ", sys_mhz, apb1_mhz);
        xQueueSend(DisplayQueueHandle, &msg, portMAX_DELAY);

        // Частота статична, достаточно обновлять раз в 5 секунд
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}