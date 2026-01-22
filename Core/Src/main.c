/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "adc.h"
#include "dma.h"
#include "iwdg.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdbool.h>
#include "fsm.h"
#include "tim_scheduler.h"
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

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static inline uint32_t read_period_snapshot(void);
static inline void mirror_in2_to_tachometer(GPIO_PinState state);
static inline void tim_atomic_clear(TIM_HandleTypeDef *htim, volatile uint32_t *overflow_counter);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static volatile bool have_prev_fall = false;
static volatile bool period_updated = false;
volatile uint32_t tim14_overflows = 0; // timer overflow counter
volatile uint32_t period_us = 0;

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

  	  // initialization variables
  	  have_prev_fall = false;
  	  period_updated = false;
  	  tim14_overflows = 0;
  	  period_us = 0;


  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  	  HAL_NVIC_SetPriority(EXTI4_15_IRQn, 0, 0);	// more important: IN2_pin
  	  HAL_NVIC_EnableIRQ(EXTI4_15_IRQn);

  	  HAL_NVIC_SetPriority(TIM16_IRQn, 1, 0);		// important interval timer
  	  HAL_NVIC_EnableIRQ(TIM16_IRQn);

  	  HAL_NVIC_SetPriority(TIM14_IRQn, 2, 0);		// not important period counter
  	  HAL_NVIC_EnableIRQ(TIM14_IRQn);

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC_Init();
  MX_USART1_UART_Init();
  MX_IWDG_Init();
  MX_TIM14_Init();
  MX_TIM16_Init();
  /* USER CODE BEGIN 2 */

  // start tim14, tick = 1 us
  if (HAL_TIM_Base_Start_IT(&htim14) != HAL_OK) {
    Error_Handler();
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
	  if(period_updated) {
		  FSM_new_period(period_us);
		  period_updated = false;
	  }
    /* USER CODE BEGIN 3 */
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI14|RCC_OSCILLATORTYPE_LSI
                              |RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSI14State = RCC_HSI14_ON;
  RCC_OscInitStruct.HSI14CalibrationValue = 16;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL6;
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enables the Clock Security System
  */
  HAL_RCC_EnableCSS();
}

/* USER CODE BEGIN 4 */

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == IN2_Pin)
    {
    	// 1) Mirroring IN2 → TAHOMETER
		GPIO_PinState state = HAL_GPIO_ReadPin(IN2_GPIO_Port, IN2_Pin);
		mirror_in2_to_tachometer(state);
		uint32_t elapsed_us = read_period_snapshot();

		// 2) Start timer if IN2 fall
		if (state == GPIO_PIN_RESET)
		{
			if(have_prev_fall)
			{
				period_us = elapsed_us;
				period_updated = true;
			}
			have_prev_fall = true;

		    // clean timer atomic
		    tim_atomic_clear(&htim14, &tim14_overflows);
		}
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM16) {
        TIM16_PeriodElapsedHandler();
    }
    else if (htim->Instance == TIM14) {
        tim14_overflows++;
    }
}


static inline uint32_t read_period_snapshot(void)
{
    uint32_t o_before, o_after;
    uint16_t cnt;
    do {
        o_before = tim14_overflows;
        cnt      = __HAL_TIM_GET_COUNTER(&htim14);
        o_after  = tim14_overflows;
    } while (o_after != o_before);
    return ((o_before << 16) | cnt);
}


static inline void mirror_in2_to_tachometer(GPIO_PinState state)
{
    if (state == GPIO_PIN_SET) {
        TAHOMETER_GPIO_Port->BSRR = TAHOMETER_Pin;                 // SET
    } else {
        TAHOMETER_GPIO_Port->BSRR = (uint32_t)TAHOMETER_Pin << 16; // RESET
    }
}


static inline void tim_atomic_clear(TIM_HandleTypeDef *htim,
                                    volatile uint32_t *overflow_counter)
{
    // Stop Update IRQ for this timer
    __HAL_TIM_DISABLE_IT(htim, TIM_IT_UPDATE);

    // Clean flag
    __HAL_TIM_CLEAR_IT(htim, TIM_IT_UPDATE);

    // Clean counter
    __HAL_TIM_SET_COUNTER(htim, 0);

    // Clean external counter (overflow)
    *overflow_counter = 0;

    // Start Update IRQ
    __HAL_TIM_ENABLE_IT(htim, TIM_IT_UPDATE);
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
