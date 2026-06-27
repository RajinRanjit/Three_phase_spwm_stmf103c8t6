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
#include <stdlib.h>
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
volatile uint8_t ptr_R = 0; 		// 0 degree
//uint8_t ptr_Y = 0; 		// -120 degree i.e. 240 degree
//uint8_t ptr_B = 0; 		// 120 degree

volatile uint16_t target_arr = 1791;
volatile uint16_t target_mod = 100;

uint16_t current_arr = 1791;		// ARR = 1791 is default for 50hz spwm
uint8_t modulation_index = 100;		//limit it between 0 - 100

//adc variables
uint16_t filtered_pot_value = 0;
uint16_t buffer_adc = 0;
uint16_t adc_difference = 0; //for hysteresis / dead band
const uint16_t deadband_threshold = 15;		// for 4095

//test pointers
uint8_t i = 0;
uint8_t j = 0;
uint8_t k = 0;
uint8_t update_counter = 0;
uint8_t adc_counter_it = 0;

//sin lookup table
// why this table? because the lowest value is 31 here and for 2nd table is 3 which mean higher frequency switching
const int16_t SINE_BASE[198] = {
    // Generate 198 points of a sine wave, scaled from -1000 to 1000
    // Example generation logic: round(1000 * sin(2 * PI * i / 198))
    0, 31, 63, 94, 125, 156, 186, 217, 247, 277, 307, 336, 365, 393, 421, 448, 474, 500, 525, 549,
    572, 595, 617, 638, 658, 677, 695, 712, 728, 743, 757, 770, 782, 793, 803, 812, 819, 826, 832, 836,
    840, 842, 844, 844, 844, 843, 840, 836, 832, 826, 819, 812, 803, 793, 782, 770, 757, 743, 728, 712,
    695, 677, 658, 638, 617, 595, 572, 549, 525, 500, 474, 448, 421, 393, 365, 336, 307, 277, 247, 217,
    186, 156, 125, 94, 63, 31, 0, -31, -63, -94, -125, -156, -186, -217, -247, -277, -307, -336, -365, -393,
    -421, -448, -474, -500, -525, -549, -572, -595, -617, -638, -658, -677, -695, -712, -728, -743, -757, -770, -782, -793,
    -803, -812, -819, -826, -832, -836, -840, -842, -844, -844, -844, -843, -840, -836, -832, -826, -819, -812, -803, -793,
    -782, -770, -757, -743, -728, -712, -695, -677, -658, -638, -617, -595, -572, -549, -525, -500, -474, -448, -421, -393,
    -365, -336, -307, -277, -247, -217, -186, -156, -125, -94, -63, -31
};

//const int16_t SINE_BASE[201] = {
//    0, 31, 62, 94, 125, 156, 186, 217, 247, 277, 307, 337, 366, 395, 424, 452, 480, 507, 534, 560,
//    586, 611, 635, 659, 682, 705, 727, 748, 769, 789, 808, 826, 844, 860, 876, 891, 905, 918, 930, 942,
//    952, 961, 970, 977, 984, 989, 994, 997, 999, 1000, 1000, 999, 997, 994, 990, 985, 979, 971, 963, 953,
//    943, 931, 919, 906, 892, 877, 861, 845, 827, 809, 791, 771, 751, 730, 708, 685, 662, 638, 614, 589,
//    563, 537, 511, 483, 455, 427, 398, 369, 340, 310, 280, 250, 220, 189, 159, 128, 97, 65, 34, 3,
//    -28, -59, -91, -122, -153, -183, -214, -244, -274, -304, -334, -363, -392, -421, -449, -477, -505, -531, -558, -583,
//    -608, -633, -657, -680, -702, -724, -746, -766, -786, -806, -824, -842, -858, -874, -889, -903, -916, -928, -940, -950,
//    -959, -968, -975, -982, -987, -992, -996, -998, -1000, -1000, -999, -998, -995, -992, -987, -981, -973, -965, -956, -945,
//    -934, -922, -910, -896, -881, -866, -849, -832, -814, -795, -776, -756, -735, -713, -691, -668, -644, -620, -595, -570,
//    -544, -517, -490, -462, -434, -405, -376, -347, -317, -287, -257, -227, -196, -166, -135, -104, -72, -41, -9
//};


// all in all we have prescale = 1 rcr = 1 50hz ref center align mode so again divide by 2
/*so, Fpwm = Fclk / [72 000 000 / {2 * (rcr+1) *(Arr + 1)* (psc +1)}]
 * 50 * 198 = 72M / {2 * 2 *2 (arr+1)}
 * ARR = 909.09 = 909 -1 = 908
 * for 50 hz ref arr = 908 * 50 = 45400;
 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void update_duty_cycle(uint16_t pot);
uint16_t calculate_ccr(uint32_t half_arr, uint8_t ptr);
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
  MX_USART2_UART_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */

  // Starting pwm and Channels
  //for channel 1
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
  //for channel 2
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
  //for channel 3
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);

  //start adc and timer 3
  HAL_TIM_Base_Start(&htim3);
  if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK) {
       Error_Handler();
  }
  HAL_ADC_Start_IT(&hadc1);


  //Intialize interrupt for sine timer (1)
  HAL_TIM_Base_Start_IT(&htim1);

  adc_counter_it = 0;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  //checks is arr value is need to be changed.
	  if (abs((int32_t)filtered_pot_value - (int32_t)buffer_adc ) > deadband_threshold ){
	  	      buffer_adc = filtered_pot_value;
	  	      update_duty_cycle(buffer_adc);
	  }
	  HAL_Delay(50);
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T3_TRGO;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_7CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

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
  htim1.Init.Prescaler = 1;
  htim1.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
  htim1.Init.Period = 909;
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
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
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
  sBreakDeadTimeConfig.DeadTime = 36;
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
  htim3.Init.Prescaler = 999;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 7199;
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
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PB12 PB13 PB14 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){
    if (htim->Instance == TIM1){
        // Ensure half_arr is declared only once at the beginning of the scope
        uint32_t half_arr = current_arr >> 1;

        // Calculate phase pointers based on ptr_R (master pointer)
        uint16_t current_ptr_Y = ptr_R + 132;
        if (current_ptr_Y >= 198) current_ptr_Y -= 198;

        uint16_t current_ptr_B = ptr_R + 66;
        if (current_ptr_B >= 198) current_ptr_B -= 198;

        // --- Logic for ptr_R (Phase R) ---
        if(ptr_R == 0){
            // Update TIM1 settings at the start of Phase R's cycle
            current_arr = target_arr;
            TIM1->ARR = current_arr;
            modulation_index = target_mod;

            // gpio bsr set b12 high, b13 and b14 low
            GPIOB->BSRR = GPIO_PIN_12; // Set B12 high
            GPIOB->BSRR = (uint32_t)GPIO_PIN_13 << 16; // Set B13 low
            GPIOB->BSRR = (uint32_t)GPIO_PIN_14 << 16; // Set B14 low
        }

        // --- Logic for current_ptr_Y (Phase Y) ---
        // This condition needs to be adjusted. If current_ptr_Y is derived,
        // it won't necessarily be 0 when ptr_R is 132.
        // It should be 'if(current_ptr_Y == 0)' for the start of its own cycle.
        // If the intent is to have a visual indicator for each phase's zero crossing,
        // then checking `current_ptr_Y == 0` (which effectively means `ptr_R == 66`
        // or `ptr_R == 198-132 = 66` after rollover) is correct.
        if(current_ptr_Y == 0){
            // gpio bsr set b13 high, b12 and b14 low
            GPIOB->BSRR = GPIO_PIN_13; // Set B13 high
            GPIOB->BSRR = (uint32_t)GPIO_PIN_12 << 16; // Set B12 low
            GPIOB->BSRR = (uint32_t)GPIO_PIN_14 << 16; // Set B14 low
        }

        // --- Logic for current_ptr_B (Phase B) ---
        // Similar to Phase Y, check `current_ptr_B == 0` (which effectively means `ptr_R == 198-66 = 132`
        // or `ptr_R == 132` after rollover).
        if (current_ptr_B == 0){
            // gpio bsr set b14 high, b13 and b12 low
            GPIOB->BSRR = GPIO_PIN_14; // Set B14 high
            GPIOB->BSRR = (uint32_t)GPIO_PIN_13 << 16; // Set B13 low
            GPIOB->BSRR = (uint32_t)GPIO_PIN_12 << 16; // Set B12 low
        }

        // calculate ccr using the global calculate_ccr function
        TIM1->CCR1 = calculate_ccr(half_arr, ptr_R);       // Phase R (0 degrees)
        TIM1->CCR2 = calculate_ccr(half_arr, current_ptr_Y); // Phase Y (240 degrees)
        TIM1->CCR3 = calculate_ccr(half_arr, current_ptr_B); // Phase B (120 degrees)

        // Increment master pointer and handle rollover
        ptr_R++;
        if (ptr_R >= 198) ptr_R = 0;
    }
}
//void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){
//	if (htim->Instance == TIM1){
//		//only change arr when ptr of r == 0
//		if(ptr_R == 0){
//			//changing variables
//			current_arr = target_arr;
//			TIM1->ARR = current_arr;
//			modulation_index = target_mod;
//
//
//			//gpio bsr set b12 high b13 and b14 low
//
//		}
//
//		uint32_t half_arr = current_arr >> 1;
//
//		//calculate ptr Y and B
//		uint16_t temp_Y = ptr_Y + 132;
//		if (temp_Y >= 198) temp_Y -= 198;
//		uint16_t temp_B = ptr_B + 66;
//		if (temp_B >= 198) temp_B -= 198;
//
//		if(ptr_Y == 0){
//			//gpio bsr set b13 high b12 and b14 low
//		}
//
//		if (ptr_B == 0){
//			//gpio bsr set b14 high b13 and b12 low
//		}
//
//
//		uint32_t half_arr = current_arr >> 1;
//		//calculate ccr
//		//for r
//		TIM1->CCR1 = calculate_ccr((int32_t)half_arr, ptr_R);
//
//		//for Y
//		TIM1->CCR2 = calculate_ccr((int32_t)half_arr, ptr_Y);
//
//		//for B
//		TIM1->CCR3 = calculate_ccr((int32_t)half_arr, ptr_B);
//
//		//increment every time
//		ptr_R++;
//		if (ptr_R >= 198) ptr_R = 0;
//
//	}
//}


void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc){

    if(hadc->Instance == ADC1){
        uint16_t raw_adc = HAL_ADC_GetValue(hadc);
        // Exponential Filter: pot_value = (Alpha * New) + ((1 - Alpha) * Old) alpha = 8 for mcu friendly
        // This is equivalent to alpha = 1/16, which is good for MCU without float
        // new_filtered = (raw_adc / 16) + (filtered_pot_value * 15 / 16)
        // new_filtered = (raw_adc >> 4) + (filtered_pot_value - (filtered_pot_value >> 4))
        filtered_pot_value = (uint16_t)((raw_adc >> 4) + (filtered_pot_value - (filtered_pot_value >> 4)));
        adc_counter_it++;
    }
}


void update_duty_cycle(uint16_t pot){
	float freq = 1.0f + ((float)pot * 54.0f / 4095.0f);

	// Just save the targets, don't apply to TIM1 yet
	target_arr = (uint16_t)(45400.0f / freq); //908*50

	float mod = (freq /50.0f) * 100.0f;
	if (mod > 100.0f) mod = 100.0f;   //preventing modulation index going over the limit if 1.

	target_mod = (uint8_t)mod; //so target mod cannot cross over 1 i.e. 100 here
	//target_mod = (uint8_t)((freq / 50.0f) * 100.0f);
	update_counter++;
}


//calculate compare register for timer 1 note for timer 1 only
uint16_t calculate_ccr(uint32_t half_arr, uint8_t ptr){

	// in this function modulation is global variable so need no worry hehe
	int32_t valX = (int32_t)half_arr + ((SINE_BASE[ptr] * (int32_t)modulation_index * (int32_t)half_arr) / 100000);
	// ADDED: Ensure CCR value is within bounds [0, current_arr]
	if (valX > current_arr) valX = current_arr;
	if (valX < 0) valX = 0;

	return (uint16_t)valX;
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
