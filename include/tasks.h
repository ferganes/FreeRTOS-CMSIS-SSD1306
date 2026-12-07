#ifndef TASKS_H
#define TASKS_H
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "hc_sr04.h"

extern TaskHandle_t HeartBeatHandle;
extern TaskHandle_t DisplayUpdateTaskHandle;

extern TaskHandle_t HC_SR04_TaskHandle;

extern QueueHandle_t DisplayQueueHandle;
extern QueueHandle_t I2C_ErrorQueueHandle;

// вывод частоты МК на дисплей
extern TaskHandle_t SysInfoTaskHandle;

// Экземпляр датчика из main.c
extern HC_SR04_t sensor_lidar_rear;

typedef struct {
    uint8_t x;          // Позиция по горизонтали (0..127)
    uint8_t page;       // Номер строки дисплея (0..7)
    char text[21];      // Буфер текста (21 символ + '\0' для ширины 128px при шрифте 6px)
} display_msg_t;


void Tasks_Create(void);
void vHeartBeatTask(void *argument);
void vDisplayUpdateTask(void *argument);

void vHC_SR04_Task(void *argument);

void vActuatorTask(void *argument);

// вывод частоты МК на дисплей
void vSysInfoTask(void *argument);


#endif