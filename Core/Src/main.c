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
#define LUT_SIZE        200u                 /* 200 unique points (no duplicate endpoint) */
#define LUT_MID         1190                 /* LUT midpoint (max 2380 / 2)               */
#define PHASE_MAX       (LUT_SIZE << 16)     /* Q16.16 phase span                         */
#define PHASE_120       (PHASE_MAX / 3u)
#define PHASE_240       ((PHASE_MAX * 2u) / 3u)

#define POT_50HZ_Q12    3413u                /* ADC counts at 50 Hz                       */
#define POT_MIN_Q12     20u                  /* lowest allowed frequency command          */
#define BOOST_END_Q4    (341u * 16u)         /* boost ends at 341 counts (5 Hz), Q4       */
#define DEADBAND        3                    /* counts, was 15                            */

uint32_t phase_accumulator = 0;
uint32_t phase_accumulator_240 = 0;
uint32_t phase_accumulator_120 = 0;

volatile uint32_t phase_step_q16_16 = 0;
volatile uint16_t mod_index_q10 = 0;

/* Filter state kept at 16x (4 extra bits) so slow changes aren't truncated away */
volatile uint32_t pot_acc = POT_MIN_Q12 * 16u;
volatile uint16_t filtered_pot_q12_freq = POT_MIN_Q12;   /* 0..4095 */

volatile uint16_t index_x = 0;
volatile uint16_t CCR_to_assign0 = 0;
volatile uint16_t CCR_to_assign240 = 0;
volatile uint16_t CCR_to_assign120 = 0;

const uint16_t ARR_default = 2388;

uint16_t buffer_adc = 0;
uint16_t update_counter = 0;
uint16_t inter_counter = 0;

static uint32_t adc_timer = 0;

/* 200 unique points: the old duplicate final 1190 has been removed. */
const uint16_t svpwm_lut[] = { 1190, 1253, 1317, 1380, 1443, 1505, 1568,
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
		444, 504, 565, 627, 688, 750, 813, 875, 938, 1001, 1064, 1127 };

/* Compile-time check that the table really has LUT_SIZE entries */
_Static_assert(sizeof(svpwm_lut) / sizeof(svpwm_lut[0]) == LUT_SIZE,
		"svpwm_lut must have exactly LUT_SIZE entries");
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
void calculate_modulation_index(void) {
	uint32_t acc = pot_acc;                       /* Q4: 16 * ADC counts */

	/* V/f ratio: 1024 (100 %) at 50 Hz */
	uint32_t base = (acc * 1024u) / (POT_50HZ_Q12 * 16u);

	/* Low-speed voltage boost, linear, fine resolution (multiply before divide) */
	uint32_t boost = 0;
	if (acc < BOOST_END_Q4) {
		boost = (2u * 153u * (BOOST_END_Q4 - acc)) / BOOST_END_Q4;
	}

	uint32_t mod = base + boost;
	if (mod > 1024u)
		mod = 1024u;

	/* Phase step in Q16.16 LUT points per PWM update; acc<<12 == (counts<<16) */
	uint32_t step = (acc << 12) / POT_50HZ_Q12;

	__disable_irq();
	mod_index_q10 = (uint16_t) mod;
	phase_step_q16_16 = step;
	__enable_irq();
}

/* Modulate only the AC part around mid-scale so the average duty stays at
 * 50 % for every modulation index (no pulse collapse at low amplitude). */
static inline uint16_t find_ccr(uint32_t phase_accumulated, uint32_t mod) {
	uint32_t frac = phase_accumulated & 0xFFFF;
	uint32_t x1 = phase_accumulated >> 16;
	uint32_t x2 = x1 + 1;
	if (x2 >= LUT_SIZE)
		x2 = 0;

	int32_t f1 = svpwm_lut[x1];
	int32_t f2 = svpwm_lut[x2];
	int32_t interp = f1 + (((f2 - f1) * (int32_t) frac) >> 16);

	int32_t ac = interp - LUT_MID;
	int32_t duty = (int32_t) (ARR_default / 2) + ((ac * (int32_t) mod) >> 10);

	if (duty < 0)
		duty = 0;
	if (duty > (int32_t) ARR_default)
		duty = ARR_default;

	return (uint16_t) (ARR_default - duty);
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

					uint16_t cur = (uint16_t) (pot_acc >> 4);
					if (abs((int32_t) cur - (int32_t) buffer_adc) >= DEADBAND) {
						calculate_modulation_index();
						buffer_adc = cur;
					}
				}

		/* UART every 250 ms */
		//if (HAL_GetTick() - uart_timer >= 250) {
//			uart_timer = HAL_GetTick();
//
//			memset(msg, 0, sizeof(msg));
//
//			snprintf(msg, sizeof(msg), "MOD:%lu,PHASE:%lu\r\n",
//					(unsigned long) mod_index_q10,
//					(unsigned long) phase_step_q16_16);
//
//			HAL_UART_Transmit(&huart2, (uint8_t*) msg, strlen(msg), 32);
//		}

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

		/* Snapshot once so all three phases use the same values */
		uint32_t step = phase_step_q16_16;
		uint32_t mod = mod_index_q10;

		/* 1. Advance phase */
		phase_accumulator += step;
		if (phase_accumulator >= PHASE_MAX)
			phase_accumulator -= PHASE_MAX;

		/* 2. Phase offsets of exactly 1/3 and 2/3 of the table (Q16.16) */
		phase_accumulator_240 = phase_accumulator + PHASE_120;
		if (phase_accumulator_240 >= PHASE_MAX)
			phase_accumulator_240 -= PHASE_MAX;

		phase_accumulator_120 = phase_accumulator + PHASE_240;
		if (phase_accumulator_120 >= PHASE_MAX)
			phase_accumulator_120 -= PHASE_MAX;

		CCR_to_assign0 = find_ccr(phase_accumulator, mod);
		CCR_to_assign240 = find_ccr(phase_accumulator_240, mod);
		CCR_to_assign120 = find_ccr(phase_accumulator_120, mod);
		index_x = (uint16_t) (phase_accumulator >> 16);

		/* 3. Update compare registers */
		TIM1->CCR1 = CCR_to_assign0;
		TIM1->CCR2 = CCR_to_assign240;
		TIM1->CCR3 = CCR_to_assign120;

		/* 4. One-third-cycle marker pin */
		if (phase_accumulator < PHASE_120) {
			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);
		} else {
			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
		}
	}
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) {
	if (hadc->Instance == ADC1) {
		uint32_t raw_adc = HAL_ADC_GetValue(hadc);

		/* Exponential filter, alpha = 1/16, with 4 fractional bits retained.
		 * Steady state: acc == 16 * raw. */
		uint32_t acc = pot_acc;
		acc += raw_adc - (acc >> 4);

		if (acc < POT_MIN_Q12 * 16u)
			acc = POT_MIN_Q12 * 16u;

		pot_acc = acc;
		filtered_pot_q12_freq = (uint16_t) (acc >> 4);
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
