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
#include <stdlib.h>
#include <string.h>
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
ADC_HandleTypeDef hadc;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
uint32_t phase_accumulator = 0;
uint32_t phase_accumulator_240 = 0;
uint32_t phase_accumulator_120 = 0;
uint32_t phase_step_q16_16 = 0;
//uint32_t max_phase_step = ;
uint32_t max_phase = 201 << 16;

volatile uint16_t index_0 = 0;
volatile uint16_t index_240 = 0;
volatile uint16_t index_120 = 0;
volatile uint16_t index_x = 0;

volatile uint16_t CCR_to_assign0 = 0;
volatile uint16_t CCR_to_assign240 = 0;
volatile uint16_t CCR_to_assign120 = 0;

uint16_t ARR_default = 2388;

uint16_t raw_pot_q12_freq = 0;
volatile uint16_t filtered_pot_q12_freq = 0; //0 - 4096 is 0 - 60

uint16_t raw_pot_q12_amp = 0;
volatile uint16_t filtered_pot_q12_amp = 0; //0 - 4096 is 0 - 60

const uint16_t deadband_threshold = 15;
uint16_t buffer_adc = 0;

uint16_t update_counter = 0;
uint16_t inter_counter = 0;

float freq_float = 0;

uint16_t boost = 0;
uint16_t base_mod = 0;
uint16_t mod_index_q10 = 0;

char msg[80];

static uint32_t adc_timer = 0;
static uint32_t uart_timer = 0;

const uint16_t svpwm_lut[201] = { 1190, 1253, 1317, 1380, 1443, 1505, 1568,
		1630, 1692, 1754, 1815, 1876, 1936, 1996, 2056, 2114, 2173, 2217, 2233,
		2249, 2265, 2279, 2293, 2306, 2317, 2328, 2338, 2347, 2355, 2362, 2368,
		2373, 2376, 2379, 2380, 2380, 2379, 2377, 2373, 2368, 2362, 2355, 2346,
		2336, 2325, 2312, 2298, 2283, 2266, 2248, 2229, 2248, 2266, 2283, 2298,
		2312, 2325, 2336, 2346, 2355, 2362, 2368, 2373, 2377, 2379, 2380, 2380,
		2379, 2376, 2373, 2368, 2362, 2355, 2347, 2338, 2328, 2317, 2306, 2293,
		2279, 2265, 2249, 2233, 2217, 2173, 2114, 2056, 1996, 1936, 1876, 1815,
		1754, 1692, 1630, 1568, 1505, 1443, 1380, 1317, 1253, 1190, 1127, 1064,
		1001, 938, 875, 813, 750, 688, 627, 565, 504, 444, 384, 325, 266, 208,
		164, 147, 131, 116, 101, 88, 75, 63, 52, 42, 33, 25, 18, 12, 8, 4, 2, 0,
		0, 1, 4, 7, 12, 18, 25, 34, 44, 55, 68, 82, 97, 114, 132, 151, 132, 114,
		97, 82, 68, 55, 44, 34, 25, 18, 12, 7, 4, 1, 0, 0, 2, 4, 8, 12, 18, 25,
		33, 42, 52, 63, 75, 88, 101, 116, 131, 147, 164, 208, 266, 325, 384,
		444, 504, 565, 627, 688, 750, 813, 875, 938, 1001, 1064, 1127, 1190 };
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void calculate_modulation_index() {
	// if(filtered_pot_q12 == 0){
	// filtered_pot_q12 = 204;
	// }

	boost = 0;                         // 0-1024
	base_mod = (filtered_pot_q12_freq * 1024 / 3413);
	if (base_mod > 1024)
		base_mod = 1024;

	if (filtered_pot_q12_freq < 341) {			//adc 341 =5 hz mod 153 = 15%
		boost = 2 * (153 * (341 - filtered_pot_q12_freq) / 341);
	}

	mod_index_q10 = base_mod + boost;

	if (mod_index_q10 > 1024)
		mod_index_q10 = 1024;

	phase_step_q16_16 = ((uint32_t) filtered_pot_q12_freq << 16) / (3413); // at 50hz adc => 3413

	//printf("mod_index = %d\t0x%x", mod_index_q10,mod_index_q10);
	//printf("\neach step = %d\t0x%x",phase_step_q16_16,phase_step_q16_16);
}

uint16_t find_ccr(uint32_t phase_accumulated) {

	uint32_t frac = phase_accumulated & 0xFFFF;

	uint16_t x1 = phase_accumulated >> 16;
	index_x = x1;
	uint16_t x2 = x1 + 1;
	if (x2 >= 201) {
		x2 = 0;
	}

	uint16_t func1 = svpwm_lut[x1];
	uint16_t func2 = svpwm_lut[x2];

	int32_t del = (int32_t) func2 - (int32_t) func1;

	int32_t interpolated_val = func1 + ((del * (int32_t) frac) >> 16);

	uint32_t duty_cycle = ((uint32_t) interpolated_val
			* (uint32_t) mod_index_q10) >> 10;

	uint16_t ccr_for_assigning = ARR_default - duty_cycle;

	return ccr_for_assigning;
}


//not called anywhere
void calculate_freq_from_pot() {
	freq_float = (float) filtered_pot_q12_freq * 60 / 4096;
	//printf("\nreverse calculate freq = %f\n",freq_float);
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
  MX_ADC_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
	// 1. Start PWM and Complementary PWM for Channel 1
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);

	// 2. Start PWM and Complementary PWM for Channel 2
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
	HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);

	// 2. Start PWM and Complementary PWM for Channel 3
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
	HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);

	// 3. Start the Trigger for ADC (TIM3)
	HAL_TIM_Base_Start(&htim3);
	if (HAL_ADCEx_Calibration_Start(&hadc) != HAL_OK) {
		Error_Handler();
	}
	HAL_ADC_Start_IT(&hadc);

	// 4. Finally, start the Sine Update Interrupt
	HAL_TIM_Base_Start_IT(&htim1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	while (1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		if (HAL_GetTick() - adc_timer >= 50) {
			adc_timer = HAL_GetTick();

			if (abs((int32_t) filtered_pot_q12_freq - (int32_t) buffer_adc)>= deadband_threshold) {
				calculate_modulation_index();

				buffer_adc = filtered_pot_q12_freq;

				//calculate_freq_from_pot();
			}
		}

		/* UART every 250 ms */
		if (HAL_GetTick() - uart_timer >= 250) {
//			uart_timer = HAL_GetTick();
//
//			memset(msg, 0, sizeof(msg));
//
//			snprintf(msg, sizeof(msg), "MOD:%lu,PHASE:%lu\r\n",
//					(unsigned long) mod_index_q10,
//					(unsigned long) phase_step_q16_16);
//
//			HAL_UART_Transmit(&huart2, (uint8_t*) msg, strlen(msg), 32);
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSI14;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSI14State = RCC_HSI14_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.HSI14CalibrationValue = 16;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL12;
  RCC_OscInitStruct.PLL.PREDIV = RCC_PREDIV_DIV1;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC_Init(void)
{

  /* USER CODE BEGIN ADC_Init 0 */

  /* USER CODE END ADC_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC_Init 1 */

  /* USER CODE END ADC_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc.Instance = ADC1;
  hadc.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc.Init.Resolution = ADC_RESOLUTION_12B;
  hadc.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc.Init.ScanConvMode = ADC_SCAN_DIRECTION_FORWARD;
  hadc.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc.Init.LowPowerAutoWait = DISABLE;
  hadc.Init.LowPowerAutoPowerOff = DISABLE;
  hadc.Init.ContinuousConvMode = DISABLE;
  hadc.Init.DiscontinuousConvMode = DISABLE;
  hadc.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T3_TRGO;
  hadc.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc.Init.DMAContinuousRequests = DISABLE;
  hadc.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  if (HAL_ADC_Init(&hadc) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel to be converted.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_RANK_CHANNEL_NUMBER;
  sConfig.SamplingTime = ADC_SAMPLETIME_71CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC_Init 2 */

  /* USER CODE END ADC_Init 2 */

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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
  htim1.Init.Period = 2388;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 1;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM2;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 16;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 799;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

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
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);

  /*Configure GPIO pin : PB14 */
  GPIO_InitStruct.Pin = GPIO_PIN_14;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
	if (htim->Instance == TIM1) {
		inter_counter++;
		//set pin b14 high
//		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, SET);

		// 1. Advance Phase
		phase_accumulator += phase_step_q16_16;
		if (phase_accumulator >= max_phase) {
			phase_accumulator -= max_phase;
		}

		// 2. Calculate CCRs
		CCR_to_assign0 = find_ccr(phase_accumulator);

		// Offset by -120 degrees (67 points in your 201-point LUT)
		phase_accumulator_240 = phase_accumulator + (67 << 16);
		if (phase_accumulator_240 >= max_phase) {
			phase_accumulator_240 -= max_phase;
		}
		CCR_to_assign240 = find_ccr(phase_accumulator_240);

		// Offset by -120 degrees (67 points in your 201-point LUT)
		phase_accumulator_120 = phase_accumulator + (134 << 16);
		if (phase_accumulator_120 >= max_phase) {
			phase_accumulator_120 -= max_phase;
		}
		CCR_to_assign120 = find_ccr(phase_accumulator_120);

		// 3. Update Hardware Registers directly (Fast!)
		TIM1->CCR1 = CCR_to_assign0;
		TIM1->CCR2 = CCR_to_assign240;
		TIM1->CCR3 = CCR_to_assign120;

		 //4. Logic for 1/3 cycle Pin
		if (phase_accumulator < (67 << 16)) {
			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, SET);
		} else {
			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, RESET);
		}

		//set pin b14 low
//		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, RESET);
	}
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) {
	if (hadc->Instance == ADC1) {
		uint16_t raw_adc = HAL_ADC_GetValue(hadc);

		// Exponential Filter: pot_value = (Alpha * New) + ((1 - Alpha) * Old) alpha = 8 for mcu friendly
		filtered_pot_q12_freq = (uint16_t) ((raw_adc >> 4)
				+ (filtered_pot_q12_freq - (filtered_pot_q12_freq >> 4)));
		if (filtered_pot_q12_freq < 20) {
			filtered_pot_q12_freq = 20;
		}
		update_counter++;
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
	while (1) {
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
