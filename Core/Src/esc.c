#include "esc.h"

static TIM_HandleTypeDef *esc_tim = NULL;

/* Motor-to-TIM3 channel mapping */
static const uint32_t esc_channels[ESC_NUM_MOTORS] =
{
    TIM_CHANNEL_1,  // M1: PA6
    TIM_CHANNEL_2,  // M2: PA7
    TIM_CHANNEL_3,  // M3: PB0
    TIM_CHANNEL_4   // M4: PB1
};

/* Limit PWM pulse width to the configured range */
static uint16_t ESC_Clamp(uint16_t pulse_us)
{
    if (pulse_us < ESC_PWM_MIN_US)
        return ESC_PWM_MIN_US;

    if (pulse_us > ESC_PWM_MAX_US)
        return ESC_PWM_MAX_US;

    return pulse_us;
}

HAL_StatusTypeDef ESC_Init(TIM_HandleTypeDef *htim)
{
    if (htim == NULL || htim->Instance != TIM3)
    {
        return HAL_ERROR;
    }

    esc_tim = htim;

    /* Set every channel to minimum throttle first */
    for (uint8_t i = 0; i < ESC_NUM_MOTORS; i++)
    {
        __HAL_TIM_SET_COMPARE(esc_tim,
                              esc_channels[i],
                              ESC_PWM_MIN_US);
    }

    /* Start all four PWM channels */
    for (uint8_t i = 0; i < ESC_NUM_MOTORS; i++)
    {
        if (HAL_TIM_PWM_Start(esc_tim, esc_channels[i]) != HAL_OK)
        {
            ESC_StopAll();

            for (uint8_t j = 0; j < ESC_NUM_MOTORS; j++)
            {
                HAL_TIM_PWM_Stop(esc_tim, esc_channels[j]);
            }

            return HAL_ERROR;
        }
    }

    return HAL_OK;
}

void ESC_WriteOne(uint8_t motor_idx, uint16_t pulse_us)
{
    if (esc_tim == NULL || motor_idx >= ESC_NUM_MOTORS)
    {
        return;
    }

    __HAL_TIM_SET_COMPARE(esc_tim,
                          esc_channels[motor_idx],
                          ESC_Clamp(pulse_us));
}

void ESC_WriteAll(uint16_t m1_us,
                  uint16_t m2_us,
                  uint16_t m3_us,
                  uint16_t m4_us)
{
    ESC_WriteOne(0, m1_us);
    ESC_WriteOne(1, m2_us);
    ESC_WriteOne(2, m3_us);
    ESC_WriteOne(3, m4_us);
}

void ESC_StopAll(void)
{
    if (esc_tim == NULL)
    {
        return;
    }

    for (uint8_t i = 0; i < ESC_NUM_MOTORS; i++)
    {
        __HAL_TIM_SET_COMPARE(esc_tim,
                              esc_channels[i],
                              ESC_PWM_MIN_US);
    }
}
