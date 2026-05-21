/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim4;

/* USER CODE BEGIN PV */
/* 开环 PWM 控制。PWM_PERIOD=3599,以下值就是占空比刻度。
   先跑起来再微调:车太快→把 PWM_BASE 调小;转弯不够灵敏→把内轮 PWM 调小。 */
#define PWM_PERIOD       3599U
#define PWM_BASE         1700U   /* 直行/外轮 PWM(~47% 占空比) */
#define PWM_FINE_TURN    1350U   /* 内轮 - 轻微偏差(差速 350) */
#define PWM_TURN         1000U   /* 内轮 - 一般转弯(差速 700) */
#define PWM_SLOW          620U   /* 内轮 - 大角度转弯(差速 1080) */
#define PWM_TURN_MIN      250U   /* 内轮 - 最外侧探头急转 */
#define MOTOR_BOOT_TEST_MS  5000U /* 临时直走测试:测完可改回 300U */
#define LEFT_ENCODER_TIMER   (&htim2) /* E2A-PA15,E2B-PB3 */
#define RIGHT_ENCODER_TIMER  (&htim1) /* E1A-PA8,E1B-PA9 */
#define ENCODER_SAMPLE_MS    20U
#define ENCODER_BALANCE_DIV  100L
#define ENCODER_BALANCE_MAX  300L
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */
void Left_Forward(uint16_t pwm_val);
void Left_Backward(uint16_t pwm_val);
void Left_Stop(void);
void Right_Forward(uint16_t pwm_val);
void Right_Backward(uint16_t pwm_val);
void Right_Stop(void);
void Car_Stop(void);
void Car_Forward(void);
void Motor_BootTest(void);
void Motor_ClosedLoopReset(void);
void Drive_ForwardClosedLoop(uint16_t left_target, uint16_t right_target);
void Line_Follow(void);
uint8_t Read_IRSensors(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* 闭环控制的上一次采样状态。 */
static uint8_t motor_closed_loop_initialized = 0U;
static uint16_t last_left_encoder_count = 0U;
static uint16_t last_right_encoder_count = 0U;
static uint32_t last_encoder_sample_tick = 0U;
static int32_t encoder_balance_correction = 0;

/* 读取编码器当前计数。 */
static uint16_t Encoder_GetCount(TIM_HandleTypeDef *htim)
{
  return (uint16_t)__HAL_TIM_GET_COUNTER(htim);
}

/* 计算本周期编码器脉冲变化量。 */
static int32_t Encoder_ReadAbsDelta(TIM_HandleTypeDef *htim, uint16_t *last_count)
{
  uint16_t now = Encoder_GetCount(htim);
  int16_t delta = (int16_t)(now - *last_count);
  *last_count = now;

  return (delta < 0) ? -(int32_t)delta : (int32_t)delta;
}

/* 限制 PWM 不超过定时器范围。 */
static uint16_t Clamp_PWM(int32_t pwm_val)
{
  if (pwm_val < 0)
  {
    return 0U;
  }
  if (pwm_val > (int32_t)PWM_PERIOD)
  {
    return PWM_PERIOD;
  }
  return (uint16_t)pwm_val;
}

/* 左轮正转。 */
void Left_Forward(uint16_t pwm_val)
{
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, pwm_val);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, 0);
}

/* 左轮反转。 */
void Left_Backward(uint16_t pwm_val)
{
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, pwm_val);
}

/* 左轮停止。 */
void Left_Stop(void)
{
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, 0);
}

/* 右轮正转。 */
void Right_Forward(uint16_t pwm_val)
{
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, pwm_val);
}

/* 右轮反转。 */
void Right_Backward(uint16_t pwm_val)
{
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, pwm_val);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 0);
}

/* 右轮停止。 */
void Right_Stop(void)
{
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 0);
}

/* 整车停止并清空闭环状态。 */
void Car_Stop(void)
{
  Left_Stop();
  Right_Stop();
  Motor_ClosedLoopReset();
}

/* 直行也走编码器闭环。 */
void Car_Forward(void)
{
  Drive_ForwardClosedLoop(PWM_BASE, PWM_BASE);
}

/* 上电后临时直走测试。 */
void Motor_BootTest(void)
{
  uint32_t start_tick = HAL_GetTick();

  while ((HAL_GetTick() - start_tick) < MOTOR_BOOT_TEST_MS)
  {
    Car_Forward();
    HAL_Delay(2);
  }
  Car_Stop();
  HAL_Delay(200);
}

/* 清零编码器和闭环修正量。 */
void Motor_ClosedLoopReset(void)
{
  __HAL_TIM_SET_COUNTER(LEFT_ENCODER_TIMER, 0);
  __HAL_TIM_SET_COUNTER(RIGHT_ENCODER_TIMER, 0);
  motor_closed_loop_initialized = 0U;
  encoder_balance_correction = 0;
}

/* 按目标 PWM 比例平衡左右轮速度。 */
void Drive_ForwardClosedLoop(uint16_t left_target, uint16_t right_target)
{
  uint32_t now_tick = HAL_GetTick();

  if (motor_closed_loop_initialized == 0U)
  {
    /* 第一次进入闭环时只记录基准,不立刻修正。 */
    last_left_encoder_count = Encoder_GetCount(LEFT_ENCODER_TIMER);
    last_right_encoder_count = Encoder_GetCount(RIGHT_ENCODER_TIMER);
    last_encoder_sample_tick = now_tick;
    encoder_balance_correction = 0;
    motor_closed_loop_initialized = 1U;
  }

  if ((now_tick - last_encoder_sample_tick) >= ENCODER_SAMPLE_MS)
  {
    /* 每 20ms 统计一次左右轮脉冲数,脉冲越多表示轮子越快。 */
    int32_t left_delta = Encoder_ReadAbsDelta(LEFT_ENCODER_TIMER, &last_left_encoder_count);
    int32_t right_delta = Encoder_ReadAbsDelta(RIGHT_ENCODER_TIMER, &last_right_encoder_count);
    /* 按目标 PWM 比例比较速度,这样转弯时也能按目标差速闭环。 */
    /* 正值:左轮偏快;负值:右轮偏快。 */
    int32_t speed_error = left_delta * (int32_t)right_target - right_delta * (int32_t)left_target;

    /* 本次采样完成,下次从当前时间重新计 20ms。 */
    last_encoder_sample_tick = now_tick;
    /* 除数越小修正越猛,除数越大修正越柔。 */
    encoder_balance_correction = speed_error / ENCODER_BALANCE_DIV;

    /* 限幅避免一次修正过大导致车抖动。 */
    if (encoder_balance_correction > ENCODER_BALANCE_MAX)
    {
      encoder_balance_correction = ENCODER_BALANCE_MAX;
    }
    else if (encoder_balance_correction < -ENCODER_BALANCE_MAX)
    {
      encoder_balance_correction = -ENCODER_BALANCE_MAX;
    }
  }

  /* 左快则减左加右;右快则加左减右。 */
  Left_Forward(Clamp_PWM((int32_t)left_target - encoder_balance_correction));
  Right_Forward(Clamp_PWM((int32_t)right_target + encoder_balance_correction));
}

/* 读取 8 路灰度/红外循迹输入。 */
uint8_t Read_IRSensors(void)
{
  return (uint8_t)(GPIOA->IDR & 0x00FFU);
}

/* 根据黑线位置选择差速转向。 */
void Line_Follow(void)
{
  uint8_t sensors = Read_IRSensors();
  int8_t position;

  /* 没检测到黑线就停车。 */
  if (sensors == 0x00U)
  {
    Car_Stop();
    return;
  }

  /* 左侧传感器为负,右侧传感器为正。 */
  position = 0;
  /* 越靠外侧权重越大,多个探头同时检测到会自动求和。 */
  if (sensors & 0x80U) position -= 7;
  if (sensors & 0x40U) position -= 5;
  if (sensors & 0x20U) position -= 3;
  if (sensors & 0x10U) position -= 1;
  if (sensors & 0x08U) position += 1;
  if (sensors & 0x04U) position += 3;
  if (sensors & 0x02U) position += 5;
  if (sensors & 0x01U) position += 7;

  uint16_t left_pwm;
  uint16_t right_pwm;

  /* 偏差越大,内轮 PWM 越低。 */
  /* position 为负说明线在左侧,减左轮;为正说明线在右侧,减右轮。 */
  if (position <= -12)      { left_pwm = PWM_TURN_MIN;  right_pwm = PWM_BASE;      }
  else if (position <= -7)  { left_pwm = PWM_SLOW;      right_pwm = PWM_BASE;      }
  else if (position <= -3)  { left_pwm = PWM_TURN;      right_pwm = PWM_BASE;      }
  else if (position <= -1)  { left_pwm = PWM_FINE_TURN; right_pwm = PWM_BASE;      }
  else if (position >=  12) { left_pwm = PWM_BASE;      right_pwm = PWM_TURN_MIN;  }
  else if (position >=   7) { left_pwm = PWM_BASE;      right_pwm = PWM_SLOW;      }
  else if (position >=   3) { left_pwm = PWM_BASE;      right_pwm = PWM_TURN;      }
  else if (position >=   1) { left_pwm = PWM_BASE;      right_pwm = PWM_FINE_TURN; }
  else                      { left_pwm = PWM_BASE;      right_pwm = PWM_BASE;      }

  Drive_ForwardClosedLoop(left_pwm, right_pwm);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM4_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  /* 启动四路电机 PWM。 */
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);
  /* 启动左右轮编码器计数。 */
  HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  Motor_ClosedLoopReset();
  Motor_BootTest();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* 主循环持续循迹。 */
    Line_Follow();
    HAL_Delay(2);
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 3599;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pins : PA0 PA1 PA2 PA3
                           PA4 PA5 PA6 PA7 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3
                          |GPIO_PIN_4|GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
