#ifndef CLOCK_H
#define CLOCK_H

// Системное тактирование ядра и шин (PLL -> 84 МГц)
void SystemClock_Config(void);

// Включение тактирования DMA, I2C, TIM
void PeriphClock_Init(void);

#endif