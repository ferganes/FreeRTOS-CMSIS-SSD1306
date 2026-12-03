#include <stdio.h>  
#include <stdint.h>
#include <stdbool.h>

#include "stm32f4xx.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "timers.h"

#include "tasks.h"
#include "framebuffer.h"
#include "I2C.h"
#include "hc_sr04.h"
#include "gpio.h" 

#define MEDIAN_WINDOW_SIZE          5U      // Размер окна медианного фильтра (количество выборок для сглаживания выбросов)
#define HC_SR04_TRIGGER_PERIOD_MS   75U     // Период опроса датчика в мс (по даташиту >= 60 мс для затухания паразитных эхо-сигналов)
#define HC_SR04_ECHO_TIMEOUT_MS     100U    // Таймаут ожидания ответного импульса Echo в мс (защита от зависания при обрыве или потере сигнала)
#define HC_SR04_MIN_DIST_MM         20U     // Минимальная измеряемая дистанция в мм (нижняя граница мертвой зоны датчика — 2 см)
#define HC_SR04_MAX_DIST_MM         4000U   // Максимальная измеряемая дистанция в мм (верхняя паспортная граница датчика — 4 м)
#define SOUND_SPEED_DIVISOR         58U     // Делитель для перевода времени импульса (мкс) в сантиметры (~29.1 мкс/см * 2 пути туда-обратно)
#define CM_TO_MM_MULTIPLIER         10U     // Множитель для перевода сантиметров в миллиметры (сохраняет точность при целочисленном делении)
#define TRIGGER_ZONE_MIN_MM         350U    // Нижняя граница диапазона измеряемого расстояния (мм)
#define TRIGGER_ZONE_MAX_MM         600U    // Верхняя граница зоны диапазона измеряемого расстояния (мм)

// Настройки пинов подключения
#define TRIG_PORT                   GPIOA
#define ECHO_PORT                   GPIOA
#define TRIG_PIN                    0U
#define ECHO_PIN                    1U
#define ECHO_TIM_AF                 1U      // AF1 для TIM2_CH2 на пине PA1

// Параметры таймера и прерываний
#define APB1_TIM_CLK_HZ             84000000U

TaskHandle_t HeartBeatHandle         = NULL;
TaskHandle_t DisplayUpdateTaskHandle = NULL;
QueueHandle_t DisplayQueueHandle     = NULL;
QueueHandle_t I2C_ErrorQueueHandle   = NULL;
TaskHandle_t HC_SR04_TaskHandle      = NULL;
QueueHandle_t EchoQueueHandle        = NULL;
TaskHandle_t SysInfoTaskHandle       = NULL;
TaskHandle_t ActuatorTaskHandle      = NULL;
QueueHandle_t ActuatorQueueHandle    = NULL;

SemaphoreHandle_t I2C1_MutexHandle   = NULL;

static TimerHandle_t TriggerTimerHandle = NULL;

static const HC_SR04_Config_t us_lidar_cfg = {
    .trig_port = TRIG_PORT,
    .echo_port = ECHO_PORT,   
    .trig_pin = TRIG_PIN,
    .echo_pin = ECHO_PIN,
    .echo_tim_af = ECHO_TIM_AF,
    .echo_tim_ch = HC_SR04_TIM_CH2,
    .tim = TIM2,
    .tim_clk_hz = APB1_TIM_CLK_HZ,
    .irqn = TIM2_IRQn 
};

static HC_SR04_t us_lidar;

void TIM2_IRQHandler(void) {
    HC_SR04_IRQHandler(&us_lidar);
}

// Колбэк драйвера HC-SR04, вызывается из прерывания TIM2
void HC_SR04_MeasureCallback(HC_SR04_t *dev, uint32_t pulse_mcs){

    (void)dev;
    
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    if (EchoQueueHandle != NULL) {
        xQueueOverwriteFromISR(EchoQueueHandle, &pulse_mcs, &xHigherPriorityTaskWoken);
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

static uint32_t MedianFilter(uint32_t new_val){

    static uint32_t buf[MEDIAN_WINDOW_SIZE] = {0};
    static uint8_t idx = 0;
    static uint8_t count = 0;

    buf[idx] = new_val;
    idx = (idx + 1U) % MEDIAN_WINDOW_SIZE;
    if (count < MEDIAN_WINDOW_SIZE) {
        count++;
    }

    uint32_t sorted[MEDIAN_WINDOW_SIZE];
    for (uint8_t i = 0; i < count; i++) {
        sorted[i] = buf[i];
    }

    for (uint8_t i = 1; i < count; i++) {
        uint32_t key = sorted[i];
        int8_t j = i - 1;
        while (j >= 0 && sorted[j] > key) {
            sorted[j + 1] = sorted[j];
            j--;
        }
        sorted[j + 1] = key;
    }

    return sorted[count / 2U];
}

static void vTriggerTimerCallback(TimerHandle_t xTimer) {    
    (void)xTimer;
    HC_SR04_Trigger(&us_lidar);
}

void Tasks_Create(void) {

    // Очереди и мьютексы
    DisplayQueueHandle   = xQueueCreate(5, sizeof(display_msg_t));
    I2C_ErrorQueueHandle = xQueueCreate(1, sizeof(i2c_status_t));
    ActuatorQueueHandle  = xQueueCreate(1, sizeof(bool));
    EchoQueueHandle      = xQueueCreate(1, sizeof(uint32_t));
    I2C1_MutexHandle     = xSemaphoreCreateMutex();

    // Инициализация ультразвукового датчика
    HC_SR04_Init(&us_lidar, &us_lidar_cfg);

    xTaskCreate(vHeartBeatTask, "HeartBeatTask", 128, NULL,
                tskIDLE_PRIORITY + 1, &HeartBeatHandle);

    xTaskCreate(vDisplayUpdateTask, "DisplayUpdateTask", 128, NULL,
                tskIDLE_PRIORITY + 1, &DisplayUpdateTaskHandle);
    
    xTaskCreate(vHC_SR04_Task, "HC_SR04_Task", 512, NULL,
                tskIDLE_PRIORITY + 2, &HC_SR04_TaskHandle);

    xTaskCreate(vActuatorTask, "ActuatorTask", 128, NULL,
                tskIDLE_PRIORITY + 2, &ActuatorTaskHandle);

    xTaskCreate(vSysInfoTask, "SysInfoTask", 256, NULL,
                tskIDLE_PRIORITY + 1, &SysInfoTaskHandle);
}

// Таска HeartBeat паттерна контроля работы МК и состояния шины I2C
void vHeartBeatTask(void *argument) {
    (void)argument;
    i2c_status_t error_code = I2C_OK;
    i2c_status_t last_error = I2C_OK;

    // Выключаем встроенный светодиод PC13
    GPIOC->BSRR = GPIO_BSRR_BS13;

    while (1) {
        if (xQueueReceive(I2C_ErrorQueueHandle, &error_code, 0) == pdPASS) {
            last_error = error_code;
        }
        
        if (last_error > I2C_OK && last_error < I2C_ERR_MAX_ERR_NUM) {
            for (uint8_t i = 0; i < last_error; i++) {
                GPIOC->BSRR = GPIO_BSRR_BR13;
                vTaskDelay(pdMS_TO_TICKS(200));
                GPIOC->BSRR = GPIO_BSRR_BS13;
                vTaskDelay(pdMS_TO_TICKS(700)); 
            }
            vTaskDelay(pdMS_TO_TICKS(3000));
        } else {            
            GPIOC->BSRR = GPIO_BSRR_BR13;   
            vTaskDelay(pdMS_TO_TICKS(10));  
            GPIOC->BSRR = GPIO_BSRR_BS13;   
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
    }     
}

// Таска обновления дисплея с автоматическим аппаратным восстановлением шины
void vDisplayUpdateTask(void *argument) {

    (void)argument;
    FrameBuffer_Clear();
    display_msg_t msg;
    
    while (1) {       
        if (xQueueReceive(DisplayQueueHandle, &msg, portMAX_DELAY) == pdPASS) {
            do {
                FrameBuffer_WriteString(FrameBuffer_GetBuffer(), msg.text, msg.x, msg.page);
            } while (xQueueReceive(DisplayQueueHandle, &msg, 0) == pdPASS);

            xSemaphoreTake(I2C1_MutexHandle, portMAX_DELAY);

            uint8_t status = I2Cx_StartTransfer(I2C1, 0x78, 0x40); 

            if (status == I2C_OK) {
                DMA1->HIFCR = DMA_HIFCR_CTCIF6 | DMA_HIFCR_CHTIF6 | DMA_HIFCR_CTEIF6 | DMA_HIFCR_CDMEIF6 | DMA_HIFCR_CFEIF6;
                DMA1_Stream6->NDTR = FrameBuffer_GetSize();
                I2C1->CR2 |= I2C_CR2_DMAEN;   
                DMA1_Stream6->CR |= DMA_SxCR_EN;

                bool is_BTF_received = (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500)) > 0);

                if (is_BTF_received) {
                    status = I2Cx_StopTransfer(I2C1);
                } else {
                    status = I2C_ERR_BTF_TIMEOUT; 
                }

                I2C1->CR2 &= ~I2C_CR2_DMAEN;
                DMA1_Stream6->CR &= ~DMA_SxCR_EN;
            }

            if (status != I2C_OK) {                    
                xQueueOverwrite(I2C_ErrorQueueHandle, &status);  
                
                I2C1->CR1 |= I2C_CR1_SWRST;   
                I2C1->CR1 &= ~I2C_CR1_SWRST;  
                I2Cx_init(I2C1);              
                
                xSemaphoreGive(I2C1_MutexHandle);
                vTaskDelay(pdMS_TO_TICKS(500));
                continue;         
            } else {
                uint8_t clear_err = I2C_OK;
                xQueueOverwrite(I2C_ErrorQueueHandle, &clear_err); 
            }

            xSemaphoreGive(I2C1_MutexHandle);
        }
    }
}

// Event-driven таска опроса ультразвукового дальномера HC-SR04 (PA0 -> Trig, PA1 -> Echo)
void vHC_SR04_Task(void *argument) {
    (void)argument;

    display_msg_t msg = { .x = 0, .page = 2 };
    uint32_t echo_duration_mcs = 0;

    TriggerTimerHandle = xTimerCreate("TrigTmr", pdMS_TO_TICKS(HC_SR04_TRIGGER_PERIOD_MS), pdTRUE, NULL, vTriggerTimerCallback);
    configASSERT(TriggerTimerHandle != NULL);
    xTimerStart(TriggerTimerHandle, 0);

    while (1) {
        bool is_in_trigger_zone = false;

        if (xQueueReceive(EchoQueueHandle, &echo_duration_mcs, pdMS_TO_TICKS(HC_SR04_ECHO_TIMEOUT_MS)) == pdPASS) {
            if (echo_duration_mcs != HC_SR04_EVENT_OUT_OF_RANGE) {
                uint32_t dist_mm = (echo_duration_mcs * CM_TO_MM_MULTIPLIER) / SOUND_SPEED_DIVISOR;

                if (dist_mm >= HC_SR04_MIN_DIST_MM && dist_mm <= HC_SR04_MAX_DIST_MM) {
                    uint32_t filtered_mm = MedianFilter(dist_mm);
                    snprintf(msg.text, sizeof(msg.text), "Dist: %4lu mm       ", filtered_mm);

                    if (filtered_mm > 350U && filtered_mm < 600U) {
                        is_in_trigger_zone = true;
                    }
                } else {
                    snprintf(msg.text, sizeof(msg.text), "Dist: Out of range  ");
                }
            } else {
                snprintf(msg.text, sizeof(msg.text), "Dist: Out of range  ");
            }
        } else {
            snprintf(msg.text, sizeof(msg.text), "HC-SR04: Timeout    ");
        }

        xQueueOverwrite(ActuatorQueueHandle, &is_in_trigger_zone);
        xQueueSend(DisplayQueueHandle, &msg, portMAX_DELAY);
    }
}

// Таска управления исполнительным механизмом на PB5
void vActuatorTask(void *argument) {
    (void)argument;

    display_msg_t t = { .x = 0, .page = 4 };
    bool target_state = false;
    bool current_state = false;

    GPIO_ResetPin(GPIOB, 5);

    while (1) {
        if (xQueueReceive(ActuatorQueueHandle, &target_state, portMAX_DELAY) == pdPASS) {
            if (target_state != current_state) {
                current_state = target_state;

                if (current_state) {
                    GPIO_SetPin(GPIOB, 5);
                    snprintf(t.text, sizeof(t.text), "Start               ");
                } else {
                    GPIO_ResetPin(GPIOB, 5);
                    snprintf(t.text, sizeof(t.text), "                    ");
                }

                xQueueSend(DisplayQueueHandle, &t, portMAX_DELAY);
            }
        }
    }
}

// Выводит частоту системы и шины на дисплей
void vSysInfoTask(void *argument) {
    (void)argument;
    display_msg_t msg = { .x = 0, .page = 0 };

    SystemCoreClockUpdate();
    uint32_t sys_mhz = SystemCoreClock / 1000000U;

    uint32_t ppre1 = (RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos;
    uint32_t apb1_clk = SystemCoreClock;

    if (ppre1 >= 4U) {
        apb1_clk = SystemCoreClock >> (ppre1 - 3U);
    }
    uint32_t apb1_mhz = apb1_clk / 1000000U;

    while (1) {
        snprintf(msg.text, sizeof(msg.text), "SYS:%luM APB1:%luM ", sys_mhz, apb1_mhz);
        xQueueSend(DisplayQueueHandle, &msg, portMAX_DELAY);
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}
