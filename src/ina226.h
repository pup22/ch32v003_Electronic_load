#pragma once

#include <stdint.h>
#include <stdbool.h>

typedef enum { AVG1, AVG4, AVG16, AVG64, AVG128, AVG256, AVG512, AVG1024 } avgmode_t;
typedef enum { US140, US204, US332, US588, US1100, US2116, US4156, US8244 } convtime_t;

// Инициализация: проверка ID, сброс, непрерывный режим (шунт + шина)
bool ina226_begin(uint8_t addr, avgmode_t avg, convtime_t vbusTime, convtime_t shuntTime);
// Новый результат готов? (чтение регистра Mask/Enable сбрасывает флаг CVRF)
bool ina226_ready(bool *ready);
// Сырые значения: шунт (LSB = 2.5 мкВ, со знаком), шина (LSB = 1.25 мВ)
bool ina226_read(int16_t *shuntRaw, uint16_t *busRaw);
