#ifndef HC_SR04_H
#define HC_SR04_H

#include <stdint.h>
#include <stdbool.h>

// Статусы замера расстояния
typedef enum {
    HC_SR04_OK = 0,
    HC_SR04_ERR_TIMEOUT,      // Нет ответа от датчика (таймаут прерывания)
    HC_SR04_ERR_OUT_OF_RANGE  // Выход за рабочий диапазон (20..4000 мм)
} hc_sr04_status_t;

void HC_SR04_Init(void);

// Замер расстояния в миллиметрах
hc_sr04_status_t HC_SR04_MeasureMM(uint32_t *distance_mm);

#endif
