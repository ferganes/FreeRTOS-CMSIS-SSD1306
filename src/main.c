#include "stm32f4xx.h"
#include "FreeRTOS.h"
#include "task.h"

#include "clock.h"
#include "tasks.h"
#include "board.h"

int main(void) {

    // Переключаем ядро на 84 МГц
    SystemClock_Config();

    // Power-On Reset для переходных процессов
    volatile uint32_t delay_counter = 500000;
    while (delay_counter--) { __NOP(); }

    PeriphClock_Init();

    Board_Pins_Init();
    Board_Peripheral_Init();

    Tasks_Create();

    // Запуск планировщика FreeRTOS
    vTaskStartScheduler();

    while (1) {}
}