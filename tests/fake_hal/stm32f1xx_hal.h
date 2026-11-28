#ifndef FAKE_STM32F1XX_HAL_H
#define FAKE_STM32F1XX_HAL_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
    int unused;
} GPIO_TypeDef;

typedef struct {
    uint32_t ccr[4];
} TIM_HandleTypeDef;

typedef struct {
    int unused;
} UART_HandleTypeDef;

#define TIM_CHANNEL_1 0x00000000U
#define TIM_CHANNEL_2 0x00000004U
#define TIM_CHANNEL_3 0x00000008U
#define TIM_CHANNEL_4 0x0000000CU
#define __HAL_TIM_SET_COMPARE(h, ch, v) ((h)->ccr[(ch) / 4] = (v))
#define __HAL_TIM_GET_COMPARE(h, ch) ((h)->ccr[(ch) / 4])
#define HAL_MAX_DELAY 0xFFFFFFFFU

typedef struct {
    int unused;
} I2C_HandleTypeDef;

typedef enum {
    HAL_OK = 0,
    HAL_ERROR,
    HAL_BUSY,
    HAL_TIMEOUT
} HAL_StatusTypeDef;

#define I2C_MEMADD_SIZE_8BIT 0x00000001U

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
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t Channel);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size, uint32_t Timeout);
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *hi2c, uint16_t DevAddress, uint16_t MemAddress, uint16_t MemAddSize, uint8_t *pData, uint16_t Size, uint32_t Timeout);

#endif
