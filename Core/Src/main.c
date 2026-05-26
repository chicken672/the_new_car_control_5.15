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
#include "encoder_turns.h"
#include "justfloat_uart.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  int32_t kp;
  int32_t ki;
  int32_t kd;
  int32_t integral;
  int32_t last_error;
  int32_t integral_max;
  int32_t output_max;
  uint8_t initialized;
} PID_Controller;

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

UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */
/* �?�? PWM 控制。PWM_PERIOD=3599,以下值就是占空比刻度�?
   先跑起来再微�?:车太快→�? PWM_BASE 调小;转弯不够灵敏→把内轮 PWM 调小�? */
#define PWM_PERIOD       3599U
#define PWM_BASE         1500U   /* Straight-line PWM. Lower it if the car is still too fast. */
#define LINE_CURVE_SLOWDOWN_MAX 500L
#define LINE_CURVE_SLOWDOWN_GAIN 70L
#define MOTOR_BOOT_TEST_MS  500U /* 临时直走测试:测完可改�? 300U */
#define LEFT_ENCODER_TIMER   (&htim2) /* E2A-PA15,E2B-PB3 */
#define RIGHT_ENCODER_TIMER  (&htim1) /* E1A-PA8,E1B-PA9 */
#define ENCODER_SAMPLE_MS    20U
#define PID_SCALE            100L
#define LINE_ERROR_SCALE     100L
#define LINE_KP              155L
#define LINE_KI                0L
#define LINE_KD               60L
#define LINE_INTEGRAL_MAX   2000L
#define LINE_OUTPUT_MAX     1300L
#define LINE_LOST_RECOVER_MS  500U
#define LINE_LOST_ERROR      (7L * LINE_ERROR_SCALE)
#define ENCODER_KP             1L
#define ENCODER_KI             0L
#define ENCODER_KD             0L
#define ENCODER_INTEGRAL_MAX 200000L
#define ENCODER_BALANCE_MAX   300L
#define ENCODER_COUNTS_PER_REV 1560.0f
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART3_UART_Init(void);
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
/* 闭环控制的上�?次采样状态�?? */
static uint8_t motor_closed_loop_initialized = 0U;
static uint16_t last_left_encoder_count = 0U;
static uint16_t last_right_encoder_count = 0U;
static uint32_t last_encoder_sample_tick = 0U;
static int32_t encoder_balance_correction = 0;
static int8_t line_last_direction = 0;
static uint32_t line_lost_start_tick = 0U;
static uint8_t line_lost_active = 0U;
static uint8_t line_lost_timeout = 0U;
static EncoderTurns telemetry_left_encoder;
static EncoderTurns telemetry_right_encoder;
static PID_Controller line_pid = {
  LINE_KP, LINE_KI, LINE_KD,
  0, 0,
  LINE_INTEGRAL_MAX,
  LINE_OUTPUT_MAX,
  0U
};
static PID_Controller encoder_pid = {
  ENCODER_KP, ENCODER_KI, ENCODER_KD,
  0, 0,
  ENCODER_INTEGRAL_MAX,
  ENCODER_BALANCE_MAX,
  0U
};

static int32_t Clamp_Int32(int32_t value, int32_t min_value, int32_t max_value)
{
  if (value < min_value)
  {
    return min_value;
  }
  if (value > max_value)
  {
    return max_value;
  }
  return value;
}

static void PID_Reset(PID_Controller *pid)
{
  pid->integral = 0;
  pid->last_error = 0;
  pid->initialized = 0U;
}

static int32_t PID_Update(PID_Controller *pid, int32_t error)
{
  /* derivative �? D 项使用的“误差变化量�?: 本次误差 - 上次误差�? */
  int32_t derivative = 0;
  int32_t output;

  /* 第一次运行时还没有上�?次误�?,�?以先不计�? D �?,避免启动瞬间突变�? */
  if (pid->initialized != 0U)
  {
    derivative = error - pid->last_error;
  }
  else
  {
    pid->initialized = 1U;
  }

  /* 保存本次误差,给下�?次调用计�? derivative 使用�? */
  pid->last_error = error;

  /* integral �? I 项使用的“累计误差�??,用于修正长期偏差�?
     这里做积分限�?,防止误差长时间累加后导致输出突然过大�? */
  pid->integral = Clamp_Int32(pid->integral + error,
                              -pid->integral_max,
                              pid->integral_max);

  /* 固定�? PID:
     P = kp * 当前误差, I = ki * 累计误差, D = kd * 误差变化量�??
     PID_SCALE 用来表示小数系数,例如 kp=140 �? PID_SCALE=100,等价�? Kp=1.40�? */
  output = (pid->kp * error + pid->ki * pid->integral + pid->kd * derivative) / PID_SCALE;

  /* 输出限幅,防止 PID �?次给出过大的 PWM 修正量�?? */
  return Clamp_Int32(output, -pid->output_max, pid->output_max);
}

static void Control_ResetAll(void)
{
  PID_Reset(&line_pid);
  PID_Reset(&encoder_pid);
}

/* 读取编码器当前计数�?? */
static uint16_t Encoder_GetCount(TIM_HandleTypeDef *htim)
{
  return (uint16_t)__HAL_TIM_GET_COUNTER(htim);
}

/* 计算本周期编码器脉冲变化量�?? */
static int32_t Encoder_ReadAbsDelta(TIM_HandleTypeDef *htim, uint16_t *last_count)
{
  uint16_t now = Encoder_GetCount(htim);
  int16_t delta = (int16_t)(now - *last_count);
  *last_count = now;

  return (delta < 0) ? -(int32_t)delta : (int32_t)delta;
}

/* 限制 PWM 不超过定时器范围�? */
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

static int32_t Abs_Int32(int32_t value)
{
  return (value < 0) ? -value : value;
}

static void Line_MixPWM(int32_t line_error, int32_t turn_pwm, uint16_t *left_pwm, uint16_t *right_pwm)
{
  int32_t curve_slowdown = (Abs_Int32(line_error) * LINE_CURVE_SLOWDOWN_GAIN) / LINE_ERROR_SCALE;
  int32_t curve_base = (int32_t)PWM_BASE - Clamp_Int32(curve_slowdown, 0, LINE_CURVE_SLOWDOWN_MAX);
  int32_t inner_slowdown = Abs_Int32(turn_pwm);

  if (turn_pwm < 0)
  {
    *left_pwm = Clamp_PWM(curve_base - inner_slowdown);
    *right_pwm = Clamp_PWM(curve_base);
  }
  else if (turn_pwm > 0)
  {
    *left_pwm = Clamp_PWM(curve_base);
    *right_pwm = Clamp_PWM(curve_base - inner_slowdown);
  }
  else
  {
    *left_pwm = Clamp_PWM(curve_base);
    *right_pwm = Clamp_PWM(curve_base);
  }
}

/* 左轮正转�? */
void Left_Forward(uint16_t pwm_val)
{
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, pwm_val);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, 0);
}

/* 左轮反转�? */
void Left_Backward(uint16_t pwm_val)
{
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, pwm_val);
}

/* 左轮停止�? */
void Left_Stop(void)
{
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, 0);
}

/* 右轮正转�? */
void Right_Forward(uint16_t pwm_val)
{
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, pwm_val);
}

/* 右轮反转�? */
void Right_Backward(uint16_t pwm_val)
{
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, pwm_val);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 0);
}

/* 右轮停止�? */
void Right_Stop(void)
{
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 0);
}

/* 整车停止并清空闭环状态�?? */
void Car_Stop(void)
{
  Left_Stop();
  Right_Stop();
  Motor_ClosedLoopReset();
}

/* 直行也走编码器闭环�?? */
void Car_Forward(void)
{
  Drive_ForwardClosedLoop(PWM_BASE, PWM_BASE);
}

/* 上电后临时直走测试�?? */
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

/* 清零编码器和闭环修正量�?? */
void Motor_ClosedLoopReset(void)
{
  __HAL_TIM_SET_COUNTER(LEFT_ENCODER_TIMER, 0);
  __HAL_TIM_SET_COUNTER(RIGHT_ENCODER_TIMER, 0);
  motor_closed_loop_initialized = 0U;
  encoder_balance_correction = 0;
  Control_ResetAll();
}

/* 按目�? PWM 比例平衡左右轮�?�度�? */
void Drive_ForwardClosedLoop(uint16_t left_target, uint16_t right_target)
{
  uint32_t now_tick = HAL_GetTick();

  if (motor_closed_loop_initialized == 0U)
  {
    /* 第一次进入闭环时只记录基�?,不立刻修正�?? */
    last_left_encoder_count = Encoder_GetCount(LEFT_ENCODER_TIMER);
    last_right_encoder_count = Encoder_GetCount(RIGHT_ENCODER_TIMER);
    last_encoder_sample_tick = now_tick;
    encoder_balance_correction = 0;
    motor_closed_loop_initialized = 1U;
  }

  if ((now_tick - last_encoder_sample_tick) >= ENCODER_SAMPLE_MS)
  {
    /* �? 20ms 统计�?次左右轮脉冲�?,脉冲越多表示轮子越快�? */
    int32_t left_delta = Encoder_ReadAbsDelta(LEFT_ENCODER_TIMER, &last_left_encoder_count);
    int32_t right_delta = Encoder_ReadAbsDelta(RIGHT_ENCODER_TIMER, &last_right_encoder_count);
    /* 按目�? PWM 比例比较速度,这样转弯时也能按目标差�?�闭环�?? */
    /* 正�??:左轮偏快;负�??:右轮偏快�? */
    int32_t speed_error = left_delta * (int32_t)right_target - right_delta * (int32_t)left_target;

    /* 本次采样完成,下次从当前时间重新计 20ms�? */
    last_encoder_sample_tick = now_tick;
    encoder_balance_correction = PID_Update(&encoder_pid, speed_error);
  }

  /* 左快则减左加�?;右快则加左减右�?? */
  Left_Forward(Clamp_PWM((int32_t)left_target - encoder_balance_correction));
  Right_Forward(Clamp_PWM((int32_t)right_target + encoder_balance_correction));
}

/* 读取 8 路灰�?/红外循迹输入�? */
uint8_t Read_IRSensors(void)
{
  return (uint8_t)(GPIOA->IDR & 0x00FFU);
}

static uint8_t Line_CalculateError(uint8_t sensors, int32_t *line_error)
{
  int32_t weighted_sum = 0;
  int32_t active_count = 0;

  if (sensors & 0x80U) { weighted_sum -= 7; active_count++; }
  if (sensors & 0x40U) { weighted_sum -= 5; active_count++; }
  if (sensors & 0x20U) { weighted_sum -= 3; active_count++; }
  if (sensors & 0x10U) { weighted_sum -= 1; active_count++; }
  if (sensors & 0x08U) { weighted_sum += 1; active_count++; }
  if (sensors & 0x04U) { weighted_sum += 3; active_count++; }
  if (sensors & 0x02U) { weighted_sum += 5; active_count++; }
  if (sensors & 0x01U) { weighted_sum += 7; active_count++; }

  if (active_count == 0)
  {
    return 0U;
  }

  *line_error = (weighted_sum * LINE_ERROR_SCALE) / active_count;
  return 1U;
}

static void Line_ResetLostState(void)
{
  line_lost_active = 0U;
  line_lost_timeout = 0U;
}

static void Line_UpdateLastDirection(int32_t line_error)
{
  if (line_error < 0)
  {
    line_last_direction = -1;
  }
  else if (line_error > 0)
  {
    line_last_direction = 1;
  }
}

static uint8_t Line_RecoverWhenLost(void)
{
  int32_t lost_error;
  int32_t turn_pwm;
  uint16_t left_pwm;
  uint16_t right_pwm;
  uint32_t now_tick;

  if (line_last_direction == 0)
  {
    return 0U;
  }

  now_tick = HAL_GetTick();
  if (line_lost_active == 0U)
  {
    line_lost_start_tick = now_tick;
    line_lost_active = 1U;
  }

  if ((now_tick - line_lost_start_tick) >= LINE_LOST_RECOVER_MS)
  {
    line_lost_active = 0U;
    line_lost_timeout = 1U;
    return 0U;
  }

  lost_error = (line_last_direction > 0) ? LINE_LOST_ERROR : -LINE_LOST_ERROR;
  turn_pwm = PID_Update(&line_pid, lost_error);
  Line_MixPWM(lost_error, turn_pwm, &left_pwm, &right_pwm);
  Drive_ForwardClosedLoop(left_pwm, right_pwm);
  return 1U;
}

/* 根据黑线位置选择差�?�转向�?? */
void Line_Follow(void)
{
  uint8_t sensors = Read_IRSensors();
  int32_t line_error;
  int32_t turn_pwm;

  /* 没检测到黑线就停车�?? */
  if (Line_CalculateError(sensors, &line_error) == 0U)
  {
    if ((line_lost_timeout == 0U) && (Line_RecoverWhenLost() != 0U))
    {
      return;
    }

    Car_Stop();
    return;
  }

  Line_ResetLostState();
  Line_UpdateLastDirection(line_error);

  uint16_t left_pwm;
  uint16_t right_pwm;

  /* line_error 为负说明线在左侧,降低左轮目标;为正说明线在右侧,降低右轮目标�? */
  turn_pwm = PID_Update(&line_pid, line_error);
  Line_MixPWM(line_error, turn_pwm, &left_pwm, &right_pwm);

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
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  /* 启动四路电机 PWM�? */
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);
  /* 启动左右轮编码器计数�? */
  HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  Motor_ClosedLoopReset();
  Motor_BootTest();

  uint8_t telemetry_divider = 0U;
  EncoderTurns_Init(&telemetry_left_encoder, LEFT_ENCODER_TIMER, ENCODER_COUNTS_PER_REV);
  EncoderTurns_Init(&telemetry_right_encoder, RIGHT_ENCODER_TIMER, ENCODER_COUNTS_PER_REV);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* 主循环持续循迹�?? */
    Line_Follow();
    HAL_Delay(2);
    telemetry_divider++;
    if(telemetry_divider >= 100U)
    {
      float left_turns = EncoderTurns_Update(&telemetry_left_encoder);
      float right_turns = -EncoderTurns_Update(&telemetry_right_encoder);
      telemetry_divider = 0U;
      JustFloat_Send2(&huart3,
                      left_turns,
                      right_turns,
                      10U);
    }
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
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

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
