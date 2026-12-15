#pragma once

#include <inttypes.h>

#define ARRAY_SIZE(a)   (sizeof(a) / sizeof(a[0]))

void UPDATE_REG16(volatile uint16_t *addr, uint16_t and_mask, uint16_t or_mask);
void UPDATE_REG32(volatile uint32_t *addr, uint32_t and_mask, uint32_t or_mask);

void init_systick(void);        // 1 ms системный тик
uint32_t millis(void);          // мс с момента запуска (переполнение ~49 суток)
void delay_ms(uint32_t ms);
