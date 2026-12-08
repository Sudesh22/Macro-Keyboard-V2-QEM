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
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */
volatile int32_t encoder1_position = 0;
volatile int32_t encoder2_position = 0;

static int16_t encoder1_previous_count = 0;
static int16_t encoder2_previous_count = 0;

static int16_t encoder1_accumulator = 0;
static int16_t encoder2_accumulator = 0;

uint32_t interrupt_start_time = 0;
uint8_t interrupt_active = 0;

// I2C register map
#define QEM_I2C_ADDRESS  (0x30 << 1)

#define REG_ATTACHMENT_TYPE  0x00
#define REG_INPUT_COUNT      0x01
#define REG_EVENT            0x02
#define REG_ACK              0x03
#define REG_KNOB1_COUNT      0x10
#define REG_KNOB2_COUNT      0x12

// QEM identification
#define QEM_ATTACHMENT_TYPE  0x02
#define QEM_INPUT_COUNT      0x02

// I2C communication variables
uint8_t i2c_rx_data;
uint8_t i2c_tx_buffer[2];
uint8_t i2c_register = 0;
uint8_t i2c_register_received = 0;
uint8_t i2c_error_count = 0;

// Encoder movement counters (movement since acknowledgement)
volatile int16_t knob1_movement = 0;
volatile int16_t knob2_movement = 0;

// Pending event bits
volatile uint8_t qem_event_flags = 0;

// Snapshots of the last movement values transmitted
int16_t knob1_tx_snapshot = 0;
int16_t knob2_tx_snapshot = 0;

// Snapshot validity
uint8_t knob1_snapshot_valid = 0;
uint8_t knob2_snapshot_valid = 0;

// Acknowledgement data
volatile uint8_t qem_ack_flags = 0;
uint8_t i2c_ack_data = 0;

uint8_t i2c_rx_state = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM1_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
uint8_t Encoder_Update(TIM_HandleTypeDef *htim, int16_t *previous_count, int16_t *accumulator, volatile int32_t *position)
{
    uint8_t event = 0;

    int16_t current_count = (int16_t)__HAL_TIM_GET_COUNTER(htim);
    int16_t delta = (int16_t)(current_count - *previous_count);

    *previous_count = current_count;
    *accumulator += delta;

    while(*accumulator >= 4)
    {
        (*position)++;
        *accumulator -= 4;
        event = 1;
    }

    while(*accumulator <= -4)
    {
        (*position)--;
        *accumulator += 4;
        event = 1;
    }

    return event;
}

void QEM_Prepare_TX(uint8_t reg)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    switch(reg)
    {
        case REG_ATTACHMENT_TYPE:
            i2c_tx_buffer[0] = QEM_ATTACHMENT_TYPE;
            break;

        case REG_INPUT_COUNT:
            i2c_tx_buffer[0] = QEM_INPUT_COUNT;
            break;

        case REG_EVENT:
            i2c_tx_buffer[0] = qem_event_flags;
            break;

        case REG_KNOB1_COUNT:
            knob1_tx_snapshot = knob1_movement;
            knob1_snapshot_valid = 1;

            i2c_tx_buffer[0] = (uint8_t)(knob1_tx_snapshot & 0xFF);
            i2c_tx_buffer[1] = (uint8_t)((uint16_t)knob1_tx_snapshot >> 8);
            break;

        case REG_KNOB2_COUNT:
            knob2_tx_snapshot = knob2_movement;
            knob2_snapshot_valid = 1;

            i2c_tx_buffer[0] = (uint8_t)(knob2_tx_snapshot & 0xFF);
            i2c_tx_buffer[1] = (uint8_t)((uint16_t)knob2_tx_snapshot >> 8);
            break;

        default:
            i2c_tx_buffer[0] = 0xFF;
            break;
    }

    if(!primask)
        __enable_irq();
}

void QEM_Process_ACK(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    uint8_t ack = qem_ack_flags;
    qem_ack_flags = 0;

    if(ack & 0x01)
    {
        if(knob1_snapshot_valid)
        {
            int32_t remaining = (int32_t)knob1_movement
                                - knob1_tx_snapshot;

            if(remaining > INT16_MAX) remaining = INT16_MAX;
            if(remaining < INT16_MIN) remaining = INT16_MIN;

            knob1_movement = (int16_t)remaining;
            knob1_snapshot_valid = 0;

            if(knob1_movement == 0)
                qem_event_flags &= ~0x01;
            else
                qem_event_flags |= 0x01;
        }
    }

    if(ack & 0x02)
    {
        if(knob2_snapshot_valid)
        {
            int32_t remaining = (int32_t)knob2_movement
                                - knob2_tx_snapshot;

            if(remaining > INT16_MAX) remaining = INT16_MAX;
            if(remaining < INT16_MIN) remaining = INT16_MIN;

            knob2_movement = (int16_t)remaining;
            knob2_snapshot_valid = 0;

            if(knob2_movement == 0)
                qem_event_flags &= ~0x02;
            else
                qem_event_flags |= 0x02;
        }
    }

    if(!primask)
        __enable_irq();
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
  MX_TIM3_Init();
  MX_TIM1_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  if(HAL_I2C_EnableListen_IT(&hi2c1) != HAL_OK)
  {
      Error_Handler();
  }

  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);


  encoder1_previous_count = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
  encoder2_previous_count = (int16_t)__HAL_TIM_GET_COUNTER(&htim1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  QEM_Process_ACK();

	  int32_t old_pos1 = encoder1_position;
	  int32_t old_pos2 = encoder2_position;

	  Encoder_Update(&htim3, &encoder1_previous_count,
	                 &encoder1_accumulator, &encoder1_position);

	  Encoder_Update(&htim1, &encoder2_previous_count,
	                 &encoder2_accumulator, &encoder2_position);

	  int32_t movement1 = encoder1_position - old_pos1;
	  int32_t movement2 = encoder2_position - old_pos2;

	  if(movement1 != 0 || movement2 != 0)
	  {
	      uint32_t primask = __get_PRIMASK();
	      __disable_irq();

	      int32_t new_count;

	      if(movement1 != 0)
	      {
	          new_count = (int32_t)knob1_movement + movement1;

	          if(new_count > INT16_MAX) new_count = INT16_MAX;
	          if(new_count < INT16_MIN) new_count = INT16_MIN;

	          knob1_movement = (int16_t)new_count;
	          qem_event_flags |= 0x01;
	      }

	      if(movement2 != 0)
	      {
	          new_count = (int32_t)knob2_movement + movement2;

	          if(new_count > INT16_MAX) new_count = INT16_MAX;
	          if(new_count < INT16_MIN) new_count = INT16_MIN;

	          knob2_movement = (int16_t)new_count;
	          qem_event_flags |= 0x02;
	      }

	      if(!primask)
	          __enable_irq();

	      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_SET);
	      interrupt_start_time = HAL_GetTick();
	      interrupt_active = 1;
	  }

	  if(interrupt_active && (HAL_GetTick() - interrupt_start_time >= 50))
	  {
	      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_RESET);
	      interrupt_active = 0;
	  }

	  HAL_Delay(1);
//	  encoder_count = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
//	  HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_3);
//	  HAL_Delay(100);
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

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00503D58;
  hi2c1.Init.OwnAddress1 = 96;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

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
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV2;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV2;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV2;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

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

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV2;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV2;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV2;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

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
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_RESET);

  /*Configure GPIO pin : PA3 */
  GPIO_InitStruct.Pin = GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_I2C_AddrCallback(I2C_HandleTypeDef *hi2c,
                          uint8_t TransferDirection,
                          uint16_t AddrMatchCode)
{
    if(hi2c->Instance != I2C1)
        return;

    if(TransferDirection == I2C_DIRECTION_TRANSMIT)
    {
        i2c_rx_state = 0;

        HAL_I2C_Slave_Seq_Receive_IT(
            hi2c,
            &i2c_rx_data,
            1,
			I2C_FIRST_FRAME
        );
    }
    else
    {
        QEM_Prepare_TX(i2c_register);

        uint16_t tx_length = 1;

        if(i2c_register == REG_KNOB1_COUNT ||
           i2c_register == REG_KNOB2_COUNT)
            tx_length = 2;

        HAL_I2C_Slave_Seq_Transmit_IT(
            hi2c,
            i2c_tx_buffer,
            tx_length,
            I2C_FIRST_AND_LAST_FRAME
        );
    }
}

void HAL_I2C_SlaveRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if(hi2c->Instance != I2C1)
        return;

    if(i2c_rx_state == 0)
    {
        i2c_register = i2c_rx_data;
        i2c_register_received = 1;

        if(i2c_register == REG_ACK)
        {
            i2c_rx_state = 1;

            HAL_I2C_Slave_Seq_Receive_IT(
                hi2c,
                &i2c_ack_data,
                1,
                I2C_LAST_FRAME
            );
        }
    }
    else if(i2c_rx_state == 1)
    {
        qem_ack_flags = i2c_ack_data;
        i2c_rx_state = 0;
    }
}

void HAL_I2C_SlaveTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if(hi2c->Instance != I2C1)
        return;
}

void HAL_I2C_ListenCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if(hi2c->Instance != I2C1)
        return;

    HAL_I2C_EnableListen_IT(hi2c);
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if(hi2c->Instance != I2C1)
        return;

    i2c_error_count++;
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
