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
#include "motor.h"
#include "app_motor.h"
#include <stdio.h>
#include <stdint.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define UART_COMMAND_BUFFER_SIZE 8U
#define UART_COMMAND_IDLE_TIMEOUT_MS 100U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static uint32_t last_encoder_report;
static uint8_t uart_rx_byte;
static volatile char uart_command_buffer[UART_COMMAND_BUFFER_SIZE];
static volatile uint8_t uart_command_length;
static volatile uint8_t uart_command_overflow;
static volatile uint32_t uart_last_rx_time;
static volatile uint8_t uart_response_pending;
static volatile uint8_t uart_response_valid;
static volatile int16_t uart_response_target_rpm;
static volatile uint8_t uart_rx_error_pending;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static uint8_t UART_ParseTargetRPM(const char *text, int16_t *target_rpm);
static void UART_ProcessCommandByte(uint8_t byte);
static void UART_ProcessCommandLine(const char *text, uint8_t overflow);
static void UART_CheckCommandTimeout(void);
static void UART_SendPendingResponse(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static uint8_t UART_ParseTargetRPM(const char *text, int16_t *target_rpm)
{
  uint8_t negative = 0U;
  uint8_t has_digit = 0U;
  uint32_t magnitude = 0U;
  uint32_t limit = 32767U;

  if (*text == '-' || *text == '+')
  {
    negative = (*text == '-') ? 1U : 0U;
    text++;
  }

  if (negative != 0U)
  {
    limit = 32768U;
  }

  while (*text != '\0')
  {
    uint32_t digit;

    if (*text < '0' || *text > '9')
    {
      return 0U;
    }

    digit = (uint32_t)(*text - '0');
    if (magnitude > (limit - digit) / 10U)
    {
      return 0U;
    }

    magnitude = magnitude * 10U + digit;
    has_digit = 1U;
    text++;
  }

  if (has_digit == 0U)
  {
    return 0U;
  }

  if (negative != 0U)
  {
    *target_rpm = (magnitude == 32768U) ?
                  INT16_MIN : (int16_t)-(int32_t)magnitude;
  }
  else
  {
    *target_rpm = (int16_t)magnitude;
  }

  return 1U;
}

static void UART_ProcessCommandByte(uint8_t byte)
{
  if (byte == '\r' || byte == '\n')
  {
    if (uart_command_length > 0U || uart_command_overflow != 0U)
    {
      char line[UART_COMMAND_BUFFER_SIZE];

      for (uint8_t i = 0U; i < uart_command_length; i++)
      {
        line[i] = uart_command_buffer[i];
      }
      line[uart_command_length] = '\0';
      UART_ProcessCommandLine(line, uart_command_overflow);
    }

    uart_command_length = 0U;
    uart_command_overflow = 0U;
    uart_last_rx_time = HAL_GetTick();
    return;
  }

  if (uart_command_overflow != 0U)
  {
    return;
  }

  if (uart_command_length < sizeof(uart_command_buffer) - 1U)
  {
    uart_command_buffer[uart_command_length++] = (char)byte;
    uart_command_buffer[uart_command_length] = '\0';
    uart_last_rx_time = HAL_GetTick();
  }
  else
  {
    uart_command_overflow = 1U;
    uart_last_rx_time = HAL_GetTick();
  }
}

static void UART_ProcessCommandLine(const char *text, uint8_t overflow)
{
  int16_t target_rpm;

  if (overflow == 0U && UART_ParseTargetRPM(text, &target_rpm) != 0U)
  {
    App_Motor_SetTargetRPM(target_rpm);
    uart_response_valid = 1U;
    uart_response_target_rpm = target_rpm;
  }
  else
  {
    uart_response_valid = 0U;
  }

  uart_response_pending = 1U;
}

static void UART_CheckCommandTimeout(void)
{
  char line[UART_COMMAND_BUFFER_SIZE];
  uint8_t line_length = 0U;
  uint8_t overflow = 0U;
  uint32_t interrupt_state;
  uint32_t current_time = HAL_GetTick();

  interrupt_state = __get_PRIMASK();
  __disable_irq();
  if ((uart_command_length > 0U || uart_command_overflow != 0U) &&
      current_time - uart_last_rx_time >= UART_COMMAND_IDLE_TIMEOUT_MS)
  {
    line_length = uart_command_length;
    overflow = uart_command_overflow;
    for (uint8_t i = 0U; i < line_length; i++)
    {
      line[i] = uart_command_buffer[i];
    }
    line[line_length] = '\0';
    uart_command_length = 0U;
    uart_command_overflow = 0U;
    UART_ProcessCommandLine(line, overflow);
  }
  if (interrupt_state == 0U)
  {
    __enable_irq();
  }
}

static void UART_SendPendingResponse(void)
{
  uint8_t response_pending;
  uint8_t response_valid;
  uint8_t receive_error_pending;
  int16_t target_rpm;
  char response[48];
  int length;
  uint32_t interrupt_state;

  interrupt_state = __get_PRIMASK();
  __disable_irq();
  response_pending = uart_response_pending;
  response_valid = uart_response_valid;
  target_rpm = uart_response_target_rpm;
  receive_error_pending = uart_rx_error_pending;
  uart_response_pending = 0U;
  uart_rx_error_pending = 0U;
  if (interrupt_state == 0U)
  {
    __enable_irq();
  }

  if (response_pending != 0U && response_valid != 0U)
  {
    length = snprintf(response, sizeof(response), "SETPOINT=%d RPM\r\n",
                      (int)target_rpm);
  }
  else if (response_pending != 0U)
  {
    length = snprintf(response, sizeof(response),
                      "ERR: enter signed integer RPM [-32768,32767]\r\n");
  }
  else
  {
    length = 0;
  }

  if (length > 0 &&
      (length >= (int)sizeof(response) ||
       HAL_UART_Transmit(&huart2, (uint8_t *)response, (uint16_t)length, 50U)
           != HAL_OK))
  {
    Error_Handler();
  }

  if (receive_error_pending != 0U)
  {
    static const uint8_t error_message[] = "ERR: UART receive error\r\n";

    if (HAL_UART_Transmit(&huart2, (uint8_t *)error_message,
                          sizeof(error_message) - 1U, 50U) != HAL_OK)
    {
      Error_Handler();
    }
  }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
/* Inicializaciones de CubeMX (HAL_Init, SystemClock, MX_GPIO, MX_TIM3, MX_TIM4) */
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
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
Motor_Init(&htim3, &htim4); // Inicializa hardware
  App_Motor_Init();
  last_encoder_report = HAL_GetTick();
  if (HAL_UART_Receive_IT(&huart2, &uart_rx_byte, 1U) != HAL_OK)
  {
    Error_Handler();
  }
  {
    static const uint8_t prompt[] =
        "Send signed RPM (Enter optional); 0 stops the motor\r\n";
    if (HAL_UART_Transmit(&huart2, (uint8_t *)prompt,
                          sizeof(prompt) - 1U, 50U) != HAL_OK)
    {
      Error_Handler();
    }
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    App_Motor_Run();
    UART_CheckCommandTimeout();
    UART_SendPendingResponse();

    if (HAL_GetTick() - last_encoder_report >= 10U)
    {
      const int32_t rpm_x100 = (int32_t)(Motor_GetEncoderRPM() * 100.0f);
      const int32_t absolute_rpm_x100 =
          (rpm_x100 < 0) ? -rpm_x100 : rpm_x100;
      char report[64];
      int length;

      if (rpm_x100 < 0)
      {
        length = snprintf(report, sizeof(report),
                          "RPM=-%ld.%02ld\r\n",
                          (long)(absolute_rpm_x100 / 100),
                          (long)(absolute_rpm_x100 % 100));
      }
      else
      {
        length = snprintf(report, sizeof(report),
                          "RPM=%ld.%02ld\r\n",
                          (long)(absolute_rpm_x100 / 100),
                          (long)(absolute_rpm_x100 % 100));
      }
      if (length > 0 && length < (int)sizeof(report))
      {
        HAL_UART_Transmit(&huart2, (uint8_t *)report, (uint16_t)length, 50);
      }
      last_encoder_report = HAL_GetTick();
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
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL16;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 71;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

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

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, LD2_Pin|GPIO_PIN_8, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD2_Pin PA8 */
  GPIO_InitStruct.Pin = LD2_Pin|GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    UART_ProcessCommandByte(uart_rx_byte);
    if (HAL_UART_Receive_IT(huart, &uart_rx_byte, 1U) != HAL_OK)
    {
      uart_rx_error_pending = 1U;
    }
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    uart_rx_error_pending = 1U;
    if (HAL_UART_Receive_IT(huart, &uart_rx_byte, 1U) != HAL_OK)
    {
      uart_rx_error_pending = 1U;
    }
  }
}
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
#ifdef USE_FULL_ASSERT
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
