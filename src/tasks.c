/**
 * @file    tasks.c
 * @brief   Реализация прикладных задач FreeRTOS, фильтрации данных дальномера и логики управления.
 * @details Организует многозадачное взаимодействие между ультразвуковым датчиком HC-SR04,
 *          OLED-дисплеем SSD1306 (по шине I2C1), исполнительным механизмом и светодиодной индикацией.
 */

#include <stdio.h>  
#include <stdint.h>
#include <stdbool.h>

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "timers.h"

#include "clock.h"
#include "tasks.h"
#include "framebuffer.h"
#include "I2C.h"
#include "hc_sr04.h"
#include "ssd1306.h"
#include "board.h"

/** @defgroup HC_SR04_Config Параметры измерения и фильтрации дальномера
 * @{
 */
#define MEDIAN_WINDOW_SIZE          5U      /**< Размер окна медианного фильтра (нечетное число выборок для подавления выбросов) */
#define HC_SR04_TRIGGER_PERIOD_MS   75U     /**< Период запуска измерений (мс). По даташиту >= 60 мс для затухания эхо-сигналов */
#define HC_SR04_ECHO_TIMEOUT_MS     100U    /**< Таймаут ожидания импульса Echo (мс) для защиты от зависания при обрыве линии */
#define HC_SR04_MIN_DIST_MM         20U     /**< Нижняя граница измеряемой дистанции (мм) — мертвая зона датчика (2 см) */
#define HC_SR04_MAX_DIST_MM         4000U   /**< Верхняя граница измеряемой дистанции (мм) — паспортный предел датчика (4 м) */
#define SOUND_SPEED_DIVISOR         58U     /**< Делитель для перевода длительности импульса (мкс) в сантиметры (~29.1 мкс/см * 2) */
#define CM_TO_MM_MULTIPLIER         10U     /**< Множитель перевода сантиметров в миллиметры при целочисленном расчете */
#define TRIGGER_ZONE_MIN_MM         350U    /**< Нижняя граница зоны срабатывания исполнительного механизма (мм) */
#define TRIGGER_ZONE_MAX_MM         600U    /**< Верхняя граница зоны срабатывания исполнительного механизма (мм) */
/** @} */

/** @defgroup Tasks_Global_Objects Глобальные дескрипторы объектов ядра FreeRTOS
 * @{
 */
TaskHandle_t HeartBeatHandle         = NULL; /**< Дескриптор задачи индикации */
TaskHandle_t DisplayUpdateTaskHandle = NULL; /**< Дескриптор задачи дисплея */
QueueHandle_t DisplayQueueHandle     = NULL; /**< Очередь строк для дисплея (глубина 5) */
QueueHandle_t I2C_ErrorQueueHandle   = NULL; /**< Очередь последнего кода ошибки I2C (глубина 1, перезаписываемая) */
TaskHandle_t HC_SR04_TaskHandle      = NULL; /**< Дескриптор задачи дальномера */
TaskHandle_t SysInfoTaskHandle       = NULL; /**< Дескриптор задачи системной информации */
TaskHandle_t ActuatorTaskHandle      = NULL; /**< Дескриптор задачи исполнительного механизма */
QueueHandle_t ActuatorQueueHandle    = NULL; /**< Очередь целевого состояния исполнительного механизма (глубина 1) */

SemaphoreHandle_t I2C1_MutexHandle   = NULL; /**< Мьютекс для монопольного доступа к шине I2C1 */
/** @} */


typedef struct {
    uint32_t buf[MEDIAN_WINDOW_SIZE];
    uint8_t idx;
    uint8_t count;
} Median_Filter_t;

typedef struct {
    HC_SR04_t *dev;
    QueueHandle_t QueueHandle;
    Median_Filter_t MedianFilter; 
    uint8_t x; // номер колонки
    uint8_t page;  // номер строки
    const char *dev_label;
} HC_SR04_ctx_t;

static HC_SR04_ctx_t Front_HC_SR04_ctx = {
    .dev = &front_lidar_sensor,
    .x = 0,
    .page = 2,
    .dev_label = "Front",
};

/**
 * @brief  Скользящий медианный фильтр для устранения импульсных помех дальномера.
 * @details Хранит кольцевой буфер последних @ref MEDIAN_WINDOW_SIZE измерений, сортирует копию
 *          методом вставок и возвращает центральный элемент.
 * 
 * @param[in] new_val Новое измеренное значение дистанции (в миллиметрах).
 * @param[in] reset   Если @c true — сбрасывает накопленную историю буфера (при выходе за пределы диапазона или таймауте).
 * 
 * @return Отфильтрованное значение дистанции (в миллиметрах) или @c 0 при сбросе.
 */
static uint32_t MedianFilter(uint32_t new_val, bool reset, Median_Filter_t *filter) {

    if (filter == NULL) return 0;

    if (reset) {
        filter->idx = 0;
        filter->count = 0;
        return 0;
    }

    filter->buf[filter->idx] = new_val;

    filter->idx = (filter->idx + 1U) % MEDIAN_WINDOW_SIZE;

    if (filter->count < MEDIAN_WINDOW_SIZE) {
        filter->count++;
    }

    uint32_t sorted[MEDIAN_WINDOW_SIZE];

    for (uint8_t i = 0; i < filter->count; i++) {
        sorted[i] = filter->buf[i];
    }

    /* Сортировка вставками (оптимальна для малых массивов) */
    for (uint8_t i = 1; i < filter->count; i++) {
        uint32_t key = sorted[i];
        int8_t j = i - 1;
        while (j >= 0 && sorted[j] > key) {
            sorted[j + 1] = sorted[j];
            j--;
        }
        sorted[j + 1] = key;
    }

    return sorted[filter->count / 2U];
}

/**
 * @brief  Преобразует длительность импульса Echo в расстояние, фильтрует и проверяет попадание в зону срабатывания.
 * @details Формирует текстовую строку для отображения на OLED-дисплее в структуре @p msg.
 *          При выходе значения за допустимый диапазон сбрасывает медианный фильтр.
 * 
 * @param[in]  echo_duration_mcs Длительность импульса Echo (в мкс) или маркер @c HC_SR04_EVENT_OUT_OF_RANGE.
 * @param[out] msg               Указатель на структуру сообщения дисплея для записи отформатированной строки.
 * 
 * @return @c true, если отфильтрованное расстояние находится строго внутри интервала
 *         (@ref TRIGGER_ZONE_MIN_MM, @ref TRIGGER_ZONE_MAX_MM); иначе @c false.
 */
static bool EvaluateDistance(uint32_t echo_duration_mcs, display_msg_t *msg, HC_SR04_ctx_t *ctx) {

    if (msg == NULL || ctx == NULL) return false;

    if (echo_duration_mcs == HC_SR04_EVENT_OUT_OF_RANGE) {
        snprintf(msg->text, sizeof(msg->text), "%-5s: Out of range ", ctx->dev_label);
        MedianFilter(0, true, &ctx->MedianFilter);
        return false;
    }

    uint32_t dist_mm = (echo_duration_mcs * CM_TO_MM_MULTIPLIER) / SOUND_SPEED_DIVISOR;

    if (dist_mm < HC_SR04_MIN_DIST_MM || dist_mm > HC_SR04_MAX_DIST_MM) {
        snprintf(msg->text, sizeof(msg->text), "%-5s: Out of range ", ctx->dev_label);
        MedianFilter(0, true, &ctx->MedianFilter);
        return false;
    }

    uint32_t filtered_mm = MedianFilter(dist_mm, false, &ctx->MedianFilter);
    snprintf(msg->text, sizeof(msg->text), "%-5s: %4lu mm      ", ctx->dev_label, filtered_mm);

    return (filtered_mm > TRIGGER_ZONE_MIN_MM) && (filtered_mm < TRIGGER_ZONE_MAX_MM);
}

/**
 * @brief  Функция обратного вызова программного таймера FreeRTOS для запуска замера дальномера.
 * @param[in] xTimer Дескриптор сработавшего таймера (не используется).
 */
static void TriggerTimerCallback(TimerHandle_t xTimer) {   
    
    if (xTimer == NULL) return;
    HC_SR04_t *dev = pvTimerGetTimerID(xTimer);
    if (dev == NULL) return;
    HC_SR04_Trigger(dev);
}

/**
 * @brief  Колбэк драйвера HC-SR04, вызываемый из обработчика прерывания захвата таймера (TIM2).
 * @details Передает измеренную длительность импульса в задачу @ref vHC_SR04_Task через очередь
 *          с перезаписью последнего значения (@c xQueueOverwriteFromISR).
 * 
 * @param[in] dev       Указатель на экземпляр структуры датчика (не используется).
 * @param[in] pulse_mcs Измеренная длительность высокого уровня сигнала Echo в микросекундах.
 */
void HC_SR04_MeasureCallback(HC_SR04_t *dev, uint32_t pulse_mcs){

    if (dev == NULL || dev->user_ctx == NULL) return;
    
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    QueueHandle_t queue = dev->user_ctx;

    xQueueOverwriteFromISR(queue, &pulse_mcs, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void Tasks_Create(void) {

    /* Создание очередей и мьютексов */
    DisplayQueueHandle   = xQueueCreate(5, sizeof(display_msg_t));
    I2C_ErrorQueueHandle = xQueueCreate(1, sizeof(i2c_status_t));
    ActuatorQueueHandle  = xQueueCreate(1, sizeof(bool));    
    Front_HC_SR04_ctx.QueueHandle = xQueueCreate(1, sizeof(uint32_t));

    I2C1_MutexHandle     = xSemaphoreCreateMutex();

    /* Создание задач приложения с распределением приоритетов */
    xTaskCreate(vHeartBeatTask, "HeartBeatTask", 128, NULL,
                tskIDLE_PRIORITY + 1, &HeartBeatHandle);

    xTaskCreate(vDisplayUpdateTask, "DisplayUpdateTask", 256, NULL,
                tskIDLE_PRIORITY + 1, &DisplayUpdateTaskHandle);
    
    xTaskCreate(vHC_SR04_Task, "FrontLidar", 512, &Front_HC_SR04_ctx,
                tskIDLE_PRIORITY + 2, &HC_SR04_TaskHandle);

    xTaskCreate(vActuatorTask, "ActuatorTask", 128, NULL,
                tskIDLE_PRIORITY + 2, &ActuatorTaskHandle);

    xTaskCreate(vSysInfoTask, "SysInfoTask", 256, NULL,
                tskIDLE_PRIORITY + 1, &SysInfoTaskHandle);
}

void vHeartBeatTask(void *argument) {
    (void)argument;
    i2c_status_t error_code = I2C_OK;
    i2c_status_t last_error = I2C_OK;

    /* Гасим встроенный светодиод PC13 при старте */
    Board_Led_Off();

    while (1) {
        /* Неблокирующее чтение актуального статуса шины I2C */
        if (xQueueReceive(I2C_ErrorQueueHandle, &error_code, 0) == pdPASS) {
            last_error = error_code;
        }
        
        if (last_error > I2C_OK && last_error < I2C_ERR_MAX_ERR_NUM) {
            /* Режим индикации ошибки: число вспышек соответствует коду ошибки i2c_status_t */
            for (uint8_t i = 0; i < last_error; i++) {
                Board_Led_On();
                vTaskDelay(pdMS_TO_TICKS(200));
                Board_Led_Off();
                vTaskDelay(pdMS_TO_TICKS(700)); 
            }
            vTaskDelay(pdMS_TO_TICKS(3000));
        } else {            
            /* Штатный режим HeartBeat: короткая вспышка 10 мс каждые 2 секунды */
            Board_Led_On();  
            vTaskDelay(pdMS_TO_TICKS(10));  
            Board_Led_Off();   
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
    }     
}

void vDisplayUpdateTask(void *argument) {
    (void)argument;
    display_msg_t msg;
    
    while (1) {   

        /* Ожидаем поступления хотя бы одного сообщения на отрисовку */
        if (xQueueReceive(DisplayQueueHandle, &msg, portMAX_DELAY) == pdPASS) {

            xSemaphoreTake(I2C1_MutexHandle, portMAX_DELAY);

            /* Пакетная обработка: забираем все накопившиеся сообщения из очереди за один цикл I2C */
            do {
                FrameBuffer_WriteString(FrameBuffer_GetBuffer(), msg.text, msg.x, msg.page);
            } while (xQueueReceive(DisplayQueueHandle, &msg, 0) == pdPASS);

            i2c_status_t status = SSD1306_Update();

            /* При ошибке обмена по I2C выполняем программно-аппаратный сброс шины и дисплея */
            if (status != I2C_OK) {   

                xQueueOverwrite(I2C_ErrorQueueHandle, &status);  
                
                Board_Display_And_I2Cx_Recover();
                
                xSemaphoreGive(I2C1_MutexHandle);
                vTaskDelay(pdMS_TO_TICKS(500));
                continue;        

            } else {
                /* Сбрасываем код ошибки при успешной отправке кадра */
                i2c_status_t clear_err = I2C_OK;
                xQueueOverwrite(I2C_ErrorQueueHandle, &clear_err); 
            }

            xSemaphoreGive(I2C1_MutexHandle);
        }
    }
}

void vHC_SR04_Task(void *argument) {

    HC_SR04_ctx_t *ctx = (HC_SR04_ctx_t *)argument;

    configASSERT(ctx != NULL);
    configASSERT(ctx->dev != NULL);
    configASSERT(ctx->QueueHandle != NULL);

    ctx->dev->user_ctx = ctx->QueueHandle;

    display_msg_t msg = { .x = ctx->x, .page = ctx->page };
    uint32_t echo_duration_mcs = 0;

    bool last_trigger_state = false;

    /* Инициализация и запуск периодического таймера опроса дальномера */
    TimerHandle_t trig_timer = xTimerCreate("TrigTmr", pdMS_TO_TICKS(HC_SR04_TRIGGER_PERIOD_MS), pdTRUE, ctx->dev, TriggerTimerCallback);

    configASSERT(trig_timer != NULL);
    xTimerStart(trig_timer, 0);

    while (1) {

        bool is_in_trigger_zone = false;

        /* Ожидаем результат захвата импульса из прерывания TIM2 */
        if (xQueueReceive(ctx->QueueHandle, &echo_duration_mcs, pdMS_TO_TICKS(HC_SR04_ECHO_TIMEOUT_MS)) == pdPASS) {

            is_in_trigger_zone = EvaluateDistance(echo_duration_mcs, &msg, ctx);

        } else {
            /* При таймауте сбрасываем фильтр и переводим конечный автомат датчика в исходное состояние */
            snprintf(msg.text, sizeof(msg.text), "%-5s: Timeout      ", ctx->dev_label);
            MedianFilter(0, true, &ctx->MedianFilter);
            HC_SR04_Reset(ctx->dev);
        }

        /* Уведомляем задачу исполнительного механизма только при изменении состояния (по фронту/спаду) */
        if (is_in_trigger_zone != last_trigger_state) {
            last_trigger_state = is_in_trigger_zone;
            xQueueOverwrite(ActuatorQueueHandle, &is_in_trigger_zone);
        }

        xQueueSend(DisplayQueueHandle, &msg, portMAX_DELAY);
    }    
}

void vActuatorTask(void *argument) {

    (void)argument;

    display_msg_t t = { .x = 0, .page = 4 };

    bool target_state = false;
    bool current_state = false;

    /* Безопасное исходное состояние при запуске — нагрузка выключена */
    Board_Actuator_Off();

    while (1) {

        if (xQueueReceive(ActuatorQueueHandle, &target_state, portMAX_DELAY) == pdPASS) {

            if (target_state != current_state) {

                current_state = target_state;

                if (current_state) {
                    Board_Actuator_On();
                    snprintf(t.text, sizeof(t.text), "ENGINE ON            ");
                } else {
                    Board_Actuator_Off();
                    snprintf(t.text, sizeof(t.text), "                    ");
                }                
                xQueueSend(DisplayQueueHandle, &t, portMAX_DELAY);
            }
        }
    }
}

void vSysInfoTask(void *argument) {

    (void)argument;
    display_msg_t msg = { .x = 0, .page = 0 };

    uint32_t sys_mhz = Clock_GetSysFreqHz() / 1000000U;
    uint32_t apb1_mhz = Clock_GetAPB1FreqHz() / 1000000U;

    while (1) {
        snprintf(msg.text, sizeof(msg.text), "SYS:%luM APB1:%luM ", sys_mhz, apb1_mhz);
        xQueueSend(DisplayQueueHandle, &msg, portMAX_DELAY);
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}