#ifndef JUSTFLOAT_UART_H
#define JUSTFLOAT_UART_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

HAL_StatusTypeDef JustFloat_Send(UART_HandleTypeDef *huart,
                                 const float *channels,
                                 uint16_t channel_count,
                                 uint32_t timeout);
HAL_StatusTypeDef JustFloat_Send2(UART_HandleTypeDef *huart,
                                  float channel0,
                                  float channel1,
                                  uint32_t timeout);

#endif /* JUSTFLOAT_UART_H */
