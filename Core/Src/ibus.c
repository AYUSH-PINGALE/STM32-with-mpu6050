#include "ibus.h"

static UART_HandleTypeDef *ibus_uart = NULL;
static uint8_t dma_rx_buf[IBUS_DMA_BUF_LEN];
static uint16_t read_idx = 0;

static volatile bool ibus_restart_needed = false;
static uint32_t last_restart_ms = 0;

HAL_StatusTypeDef IBUS_Init(UART_HandleTypeDef *huart, IBUS_Data_t *data)
{
    if (huart == NULL || huart->hdmarx == NULL || data == NULL)
    {
        return HAL_ERROR;
    }

    ibus_uart = huart;
    read_idx = 0;

    for (uint8_t ch = 0; ch < IBUS_NUM_CHANNELS; ch++)
    {
        data->ch[ch] = 0;
    }

    data->last_valid_ms = HAL_GetTick();
    data->failsafe = true;

    ibus_restart_needed = false;
    last_restart_ms = HAL_GetTick();

    return HAL_UART_Receive_DMA(ibus_uart, dma_rx_buf, IBUS_DMA_BUF_LEN);
}

void IBUS_OnUartError(UART_HandleTypeDef *huart)
{
    if (huart != NULL && huart == ibus_uart)
    {
        ibus_restart_needed = true;
    }
}

static uint16_t IBUS_AvailableBytes(uint16_t write_idx)
{
    if (write_idx >= read_idx)
        return write_idx - read_idx;

    return (IBUS_DMA_BUF_LEN - read_idx) + write_idx;
}

static uint8_t IBUS_PeekByte(uint16_t offset)
{
    return dma_rx_buf[(read_idx + offset) % IBUS_DMA_BUF_LEN];
}

void IBUS_Update(IBUS_Data_t *data)
{
    if (ibus_uart == NULL || ibus_uart->hdmarx == NULL || data == NULL)
        return;
    if (ibus_restart_needed || ibus_uart->RxState == HAL_UART_STATE_READY)
    {
        if ((HAL_GetTick() - last_restart_ms) >= 10)
        {
            last_restart_ms = HAL_GetTick();
            ibus_restart_needed = false;

            HAL_UART_AbortReceive(ibus_uart);
            __HAL_UART_CLEAR_OREFLAG(ibus_uart);

            read_idx = 0;

            if (HAL_UART_Receive_DMA(ibus_uart, dma_rx_buf, IBUS_DMA_BUF_LEN) != HAL_OK)
            {
                ibus_restart_needed = true;
                return;
            }
        }
    }
    uint16_t remaining =
        (uint16_t)__HAL_DMA_GET_COUNTER(ibus_uart->hdmarx);

    uint16_t write_idx =
        (uint16_t)((IBUS_DMA_BUF_LEN - remaining) % IBUS_DMA_BUF_LEN);

    while (IBUS_AvailableBytes(write_idx) >= IBUS_FRAME_LEN)
    {
        if (IBUS_PeekByte(0) == 0x20 &&
            IBUS_PeekByte(1) == 0x40)
        {
            uint16_t checksum_calc = 0xFFFF;

            for (uint8_t i = 0; i < 30; i++)
                checksum_calc -= IBUS_PeekByte(i);

            uint16_t checksum_rx =
                (uint16_t)IBUS_PeekByte(30) |
                ((uint16_t)IBUS_PeekByte(31) << 8);

            if (checksum_calc == checksum_rx)
            {
                for (uint8_t ch = 0; ch < IBUS_NUM_CHANNELS; ch++)
                {
                    uint8_t lo = IBUS_PeekByte(2 + ch * 2);
                    uint8_t hi = IBUS_PeekByte(3 + ch * 2);

                    uint16_t val =
                        (uint16_t)lo | ((uint16_t)hi << 8);

                    if (val < 1000) val = 1000;
                    if (val > 2000) val = 2000;

                    data->ch[ch] = val;
                }

                data->last_valid_ms = HAL_GetTick();
                data->failsafe = false;

                read_idx =
                    (uint16_t)((read_idx + IBUS_FRAME_LEN)
                               % IBUS_DMA_BUF_LEN);

                continue;
            }
        }

        read_idx = (uint16_t)((read_idx + 1) % IBUS_DMA_BUF_LEN);
    }

    if ((HAL_GetTick() - data->last_valid_ms) > IBUS_TIMEOUT_MS)
        data->failsafe = true;
}
