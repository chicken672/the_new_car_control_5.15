#include "encoder_turns.h"

static uint16_t EncoderTurns_ReadCount(TIM_HandleTypeDef *timer)
{
  return (uint16_t)__HAL_TIM_GET_COUNTER(timer);
}

void EncoderTurns_Init(EncoderTurns *encoder,
                       TIM_HandleTypeDef *timer,
                       float counts_per_rev)
{
  if ((encoder == NULL) || (timer == NULL) || (counts_per_rev <= 0.0f))
  {
    return;
  }

  encoder->timer = timer;
  encoder->counts_per_rev = counts_per_rev;
  EncoderTurns_Reset(encoder);
}

float EncoderTurns_Update(EncoderTurns *encoder)
{
  uint16_t current_count;

  if ((encoder == NULL) || (encoder->timer == NULL))
  {
    return 0.0f;
  }

  current_count = EncoderTurns_ReadCount(encoder->timer);
  encoder->total_count += (int16_t)(current_count - encoder->last_count);
  encoder->last_count = current_count;

  return EncoderTurns_GetTurns(encoder);
}

float EncoderTurns_GetTurns(const EncoderTurns *encoder)
{
  if ((encoder == NULL) || (encoder->counts_per_rev <= 0.0f))
  {
    return 0.0f;
  }

  return (float)encoder->total_count / encoder->counts_per_rev;
}

int32_t EncoderTurns_GetTotalCount(const EncoderTurns *encoder)
{
  if (encoder == NULL)
  {
    return 0;
  }

  return encoder->total_count;
}

void EncoderTurns_Reset(EncoderTurns *encoder)
{
  if ((encoder == NULL) || (encoder->timer == NULL))
  {
    return;
  }

  encoder->last_count = EncoderTurns_ReadCount(encoder->timer);
  encoder->total_count = 0;
}
