#include "justfloat_uart.h"

static const uint8_t JUSTFLOAT_TAIL[4] = {0x00U, 0x00U, 0x80U, 0x7FU};

HAL_StatusTypeDef JustFloat_Send(UART_HandleTypeDef *huart,
                                 const float *channels,
                                 uint16_t channel_count,
                                 uint32_t timeout)
{
  HAL_StatusTypeDef status;

  if ((huart == NULL) || (channels == NULL) || (channel_count == 0U))
  {
    return HAL_ERROR;
  }

  status = HAL_UART_Transmit(huart,
                             (const uint8_t *)channels,
                             (uint16_t)(sizeof(float) * channel_count),
                             timeout);
  if (status != HAL_OK)
  {
    return status;
  }

  return HAL_UART_Transmit(huart,
                           JUSTFLOAT_TAIL,
                           (uint16_t)sizeof(JUSTFLOAT_TAIL),
                           timeout);
}

HAL_StatusTypeDef JustFloat_Send2(UART_HandleTypeDef *huart,
                                  float channel0,
                                  float channel1,
                                  uint32_t timeout)
{
  float channels[2];

  channels[0] = channel0;
  channels[1] = channel1;

  return JustFloat_Send(huart, channels, 2U, timeout);
}
