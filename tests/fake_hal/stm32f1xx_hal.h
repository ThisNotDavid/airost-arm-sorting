#ifndef FAKE_STM32F1XX_HAL_H
#define FAKE_STM32F1XX_HAL_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
    int unused;
} GPIO_TypeDef;

extern GPIO_TypeDef fake_gpioa;
#define GPIOA (&fake_gpioa)

#define GPIO_PIN_0 ((uint16_t)0x0001)
#define GPIO_PIN_1 ((uint16_t)0x0002)
#define GPIO_PIN_2 ((uint16_t)0x0004)
#define GPIO_PIN_3 ((uint16_t)0x0008)
#define GPIO_PIN_4 ((uint16_t)0x0010)

typedef enum {
    GPIO_PIN_RESET = 0,
    GPIO_PIN_SET
} GPIO_PinState;

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state);
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
void HAL_Delay(uint32_t ms);

#endif
