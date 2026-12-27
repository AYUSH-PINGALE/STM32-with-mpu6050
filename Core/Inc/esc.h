#ifndef ESC_H
#define ESC_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

#define ESC_NUM_MOTORS   4U
#define ESC_PWM_MIN_US   1000U
#define ESC_PWM_MAX_US   2000U

HAL_StatusTypeDef ESC_Init(TIM_HandleTypeDef *htim);

void ESC_WriteOne(uint8_t motor_idx, uint16_t pulse_us);

void ESC_WriteAll(uint16_t m1_us,
                  uint16_t m2_us,
                  uint16_t m3_us,
                  uint16_t m4_us);

void ESC_StopAll(void);

#endif
