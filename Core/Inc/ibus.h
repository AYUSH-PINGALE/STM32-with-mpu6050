
#ifndef IBUS_H
#define IBUS_H

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

#define IBUS_FRAME_LEN      32
#define IBUS_DMA_BUF_LEN    128
#define IBUS_NUM_CHANNELS   6
#define IBUS_TIMEOUT_MS     50

typedef struct {
    uint16_t ch[IBUS_NUM_CHANNELS];
    uint32_t last_valid_ms;
    bool failsafe;
} IBUS_Data_t;

HAL_StatusTypeDef IBUS_Init(UART_HandleTypeDef *huart, IBUS_Data_t *data);
void IBUS_Update(IBUS_Data_t *data);
void IBUS_OnUartError(UART_HandleTypeDef *huart);

#endif
