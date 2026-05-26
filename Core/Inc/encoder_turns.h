#ifndef ENCODER_TURNS_H
#define ENCODER_TURNS_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

typedef struct
{
  TIM_HandleTypeDef *timer;
  uint16_t last_count;
  int32_t total_count;
  float counts_per_rev;
} EncoderTurns;

void EncoderTurns_Init(EncoderTurns *encoder,
                       TIM_HandleTypeDef *timer,
                       float counts_per_rev);
float EncoderTurns_Update(EncoderTurns *encoder);
float EncoderTurns_GetTurns(const EncoderTurns *encoder);
int32_t EncoderTurns_GetTotalCount(const EncoderTurns *encoder);
void EncoderTurns_Reset(EncoderTurns *encoder);

#endif /* ENCODER_TURNS_H */
