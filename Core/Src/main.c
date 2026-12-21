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
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>
#include <ctype.h>

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "letters.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum { HOME_BACKOFF, HOME_SEEK, HOME_OFFSET, HOME_DONE } home_phase_t;

typedef struct {
  uint16_t     pul_pin;
  uint16_t     dir_pin;
  uint16_t     sensor_pin;
  uint32_t     backoff_steps;   /* phase 1: steps away from the sensor */
  uint32_t     offset_steps;    /* phase 3: steps from the sensor to the start position */
  home_phase_t phase;
  uint32_t     count;
} home_axis_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MICROSTEP_SETTING 1U
#define HOME_MAX_STEPS    30000U * MICROSTEP_SETTING  /* safety limit so homing during motor init can't hang forever */

#define MAX(a, b) (((a) > (b)) ? (a) : (b))

#define TIM_CLK_FREQ 72000000
#define TICK_FREQ    (TIM_CLK_FREQ / 12U)          /* 6 MHz: timer tick rate with PSC = 11 */
#define X_BASE_FREQ  ((float)TICK_FREQ / MAX_Y)    /* 631.6 Hz: X speed with ARR = 9500 (MAX_Y) - 1 */
#define Y_BASE_FREQ  ((float)TICK_FREQ / MAX_X)    /* 1500 Hz:  Y speed with ARR = 4000 (MAX_X) - 1 */

#define X_MAX_FREQ   700.0f                        /* TIM1 / X motor limit */
#define Y_MAX_FREQ   2000.0f                       /* TIM2 / Y motor limit */

#define MAX_X 		 4000U
#define MAX_Y 		 9500U
#define MAX_XY_RATIO ((float)MAX_Y / (float)MAX_X)  /* Cast #defines to float since two #defines as ints perform int division */

/* Circles and arcs */
#define PI_F          	3.14159265f
#define ARC_MAX_ERROR 	1.0f       /* how far (in X steps) a straight chord may stray from the true arc */
#define ARC_MIN_SEGS  	12U        /* segments per full circle, at least (keeps tiny circles round-ish) */
#define ARC_MAX_SEGS  	360U       /* segments per full circle, at most (each segment costs a 50 ms pause) */
#define ARC_XY_RATIO		2.533f	   /* the factor to multiply the Y steps by to account for the difference in X and Y scaling */

/* GPIO Pins */
#define POWER_PIN		GPIO_PIN_4
#define X_PUL_PIN 	  	GPIO_PIN_0
#define Y_PUL_PIN 	  	GPIO_PIN_1
#define X_DIR_PIN 	  	GPIO_PIN_5
#define Y_DIR_PIN	 	GPIO_PIN_6
#define X_OPTICAL_PIN  	GPIO_PIN_8
#define Y_OPTICAL_PIN  	GPIO_PIN_9
#define SOLENOID_PIN   	GPIO_PIN_7

/* X and Y motor directions */
#define POS_DIR			GPIO_PIN_RESET
#define NEG_DIR			GPIO_PIN_SET

/* Solenoid levels */
#define PEN_UP_LEVEL    GPIO_PIN_RESET
#define PEN_DOWN_LEVEL  GPIO_PIN_SET


/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */

/* Interrupt flags */
volatile bool flag_turn_on = false;
volatile bool flag_turn_off = false;
volatile bool flag_x_step = false;
volatile bool flag_y_step = false;

volatile bool machine_on = false;

volatile bool x_init_phase1, x_init_phase2;
volatile bool y_init_phase1, y_init_phase2;

volatile int32_t x_pos;
volatile int32_t y_pos;

volatile bool x_finished_stage = true;   /* true = no move in progress */
volatile bool y_finished_stage = true;

volatile uint32_t x_steps_left = 0;
volatile uint32_t y_steps_left = 0;

volatile bool drawings_finished; /* temporary variable until I start accepting UART input */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */
static void delay_microseconds(uint16_t us);
static bool home_axis_update(home_axis_t *a);
static void initialize_motors(void);
static void set_pen(bool down);
static void stop_motion(void);
static void wait_for_move(void);
static void write_word(char *str);
static void write_space(void);
static void write_letter(char c);
static void arc_point(int32_t cx, int32_t cy, float radius, float angle, int32_t *x, int32_t *y);
static bool draw_arc(int32_t cx, int32_t cy, float radius, float start_deg, float sweep_deg);
static bool draw_circle(int32_t cx, int32_t cy, float radius);
static bool draw_triangle(int32_t cx, int32_t cy, float side, float point_deg);
static void timer_set_freq(TIM_HandleTypeDef *htim, float freq, uint32_t max_arr);
static void start_segment(int32_t dx, int32_t dy);
static void run_drawings(void); /* Temporary Function */
static void handle_motor_flags(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */

  /* If the supply was already on when the program was re-ran, there is no rising edge to catch,
     so start up as if one had just arrived. */
  if (HAL_GPIO_ReadPin(GPIOA, POWER_PIN) == GPIO_PIN_SET)
	  flag_turn_on = true;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  handle_motor_flags();

	  /* Handle OFF before ON: if the supply dropped and came back during a drawing, both
	     flags are set, and the machine should end up on (re-homed), not off. */
	  if (flag_turn_off)
	  {
		  flag_turn_off = false;
		  machine_on = false;
	  }

	  if (flag_turn_on)
	  {
		  flag_turn_on = false;
		  initialize_motors();
		  machine_on = !flag_turn_off;  /* homing is aborted if the supply went off again */
		  drawings_finished = false; /* temporary variable until I start accepting UART input */
	  }

	   if (machine_on)
	   {
		   if (!drawings_finished)
		   {
			   run_drawings();
		   	   drawings_finished = true;
		   }

		   /* FUTURE GOAL:
		    * accept UART input as long as machine_on is true
		    */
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  RCC_OscInitStruct.PLL.PREDIV = RCC_PREDIV_DIV1;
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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_TIM1|RCC_PERIPHCLK_TIM2
                              |RCC_PERIPHCLK_TIM34;
  PeriphClkInit.Tim1ClockSelection = RCC_TIM1CLK_HCLK;
  PeriphClkInit.Tim2ClockSelection = RCC_TIM2CLK_HCLK;
  PeriphClkInit.Tim34ClockSelection = RCC_TIM34CLK_HCLK;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 11;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 0;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OC_Init(&htim1) != HAL_OK)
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
  sConfigOC.OCMode = TIM_OCMODE_TIMING;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_OC_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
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
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 11;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 0;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OC_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_TIMING;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_OC_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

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
  htim3.Init.Prescaler = 71;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_5|GPIO_PIN_6
                          |GPIO_PIN_7, GPIO_PIN_RESET);

  /*Configure GPIO pins : PA0 PA1 PA5 PA6
                           PA7 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_5|GPIO_PIN_6
                          |GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PA4 */
  GPIO_InitStruct.Pin = GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PA8 PA9 */
  GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI4_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI4_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
static void delay_microseconds(uint16_t us)
{
    __HAL_TIM_SET_COUNTER(&htim3, 0);
    while (__HAL_TIM_GET_COUNTER(&htim3) < us);
}

/**
  * Advance one axis's homing state machine.
  * Returns true if this axis should take a step on this cycle.
  */
static bool home_axis_update(home_axis_t *a)
{
  switch (a->phase)
  {
	case HOME_BACKOFF:
	  /* Init Phase 1: Step away from the optical sensor for a fixed step count to ensure
	   * it will capture the motor at the same position during every seeking phase.
	   *
	   * +dir, fixed step count
	   * */
	  if (a->count < a->backoff_steps) { a->count++; return true; }
	  a->phase = HOME_SEEK;
	  a->count = 0;
	  HAL_GPIO_WritePin(GPIOA, a->dir_pin, NEG_DIR);    /* toward the sensor */
	  return false;                            /* skip a cycle = DIR setup time */

	case HOME_SEEK:
		/* Init Phase 2: Move the motor towards their optical sensor.
		 *
		 * -dir until the sensor trips */
	  if (HAL_GPIO_ReadPin(GPIOA, a->sensor_pin) == GPIO_PIN_SET)
	  {
		a->phase = HOME_OFFSET;
		a->count = 0;
		return false;
	  }

	  if (++a->count > HOME_MAX_STEPS)
		Error_Handler();                       /* sensor never tripped */

	  return true;

	case HOME_OFFSET:
	  /* Init Phase 3: Move the motors to their starting position for X and Y calibration.
	   *
	   * +dir (X motor) and -dir (Y motor) to the start position */
	  if (a->count < a->offset_steps) { a->count++; return true; }
	  a->phase = HOME_DONE;
	  return false;

	default:
	  return false;
  }
}

static void initialize_motors(void)
{
	home_axis_t x = { X_PUL_PIN, X_DIR_PIN, X_OPTICAL_PIN,
                    2000U, 0U, HOME_BACKOFF, 0 };
	home_axis_t y = { Y_PUL_PIN, Y_DIR_PIN, Y_OPTICAL_PIN,
                    4000U, 2200U, HOME_BACKOFF, 0 };

	/* Raise the solenoid pin and don't let the motors move on startup */
	HAL_GPIO_WritePin(GPIOA, X_PUL_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOA, Y_PUL_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOA, SOLENOID_PIN, PEN_UP_LEVEL);

	HAL_TIM_Base_Start(&htim3);

	/* Phase 1 direction for both axes: away from the sensors */
	HAL_GPIO_WritePin(GPIOA, X_DIR_PIN | Y_DIR_PIN, POS_DIR);
	HAL_Delay(1);                                /* DIR setup time */

	while (x.phase != HOME_DONE || y.phase != HOME_DONE)
	{
		if (flag_turn_off)          /* supply went off: abandon homing, re-home on the next turn-on */
			break;

		uint16_t mask = 0;
		if (home_axis_update(&x)) mask |= x.pul_pin;
		if (home_axis_update(&y)) mask |= y.pul_pin;

		if (mask)
			HAL_GPIO_WritePin(GPIOA, mask, GPIO_PIN_SET);   /* rising edge(s) */

		delay_microseconds(800);
		HAL_GPIO_WritePin(GPIOA, X_PUL_PIN | Y_PUL_PIN, GPIO_PIN_RESET);
		delay_microseconds(800);
	}

	HAL_TIM_Base_Stop(&htim3);

	x_pos = 0;
	y_pos = 0;

	x_finished_stage = true;
	y_finished_stage = true;
}

/**
  * Lower (true) or raise (false) the pen.
  * Call before start_segment(): its HAL_Delay gives the solenoid time to settle before the motors move.
  */
static void set_pen(bool down)
{
	if (flag_turn_off)              /* supply is off: keep the pen up while the drawing unwinds */
		down = false;

	HAL_GPIO_WritePin(GPIOA, SOLENOID_PIN, down ? PEN_DOWN_LEVEL : PEN_UP_LEVEL);
}

/**
  * Supply went off: stop both axes where they are, mark the move finished and lift the pen.
  * Positions are no longer trusted after this; the next turn-on re-homes.
  */
static void stop_motion(void)
{
	HAL_TIM_PWM_Stop_IT(&htim1, TIM_CHANNEL_1);
	HAL_TIM_PWM_Stop_IT(&htim2, TIM_CHANNEL_1);

	x_steps_left = 0;
	y_steps_left = 0;
	x_finished_stage = true;
	y_finished_stage = true;
	flag_x_step = false;
	flag_y_step = false;

	HAL_GPIO_WritePin(GPIOA, X_PUL_PIN | Y_PUL_PIN, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOA, SOLENOID_PIN, PEN_UP_LEVEL);
}

/**
  * Safety net: Block until the current move (if any) has finished on both axes.
  * Returns early (stopping the motors) if the supply goes off.
  */
static void wait_for_move(void)
{
	while (1)
	{
		handle_motor_flags();

		if (x_finished_stage && y_finished_stage)
			return;

		if (flag_turn_off)
		{
			stop_motion();
			return;
		}
	}
}

static void write_word(char *str)
{
	char *ptr = str;
	while (*ptr != '\0') {
		write_letter(*ptr);
		ptr++;
	}
}

static void write_space(void)
{
	write_letter(' ');
}

/**
  * Draw one character, starting from the current pen position, and return once it is finished.
  * Afterwards the pen is up at the start of the next letter (LETTER_ADVANCE steps to the right).
  * Characters without a letter shape (e.g. a space) just move LETTER_ADVANCE with the pen up.
  */
static void write_letter(char c)
{
	const letter_t *l = letter_for_char((char)tolower((unsigned char)c));

	if (l == NULL)
	{
		set_pen(false);
		start_segment(LETTER_ADVANCE, 0);
		wait_for_move();
		return;
	}

	/* There are (num_points - 1) segments: stage i goes from point i to point i + 1 */
	for (uint32_t stage = 0; stage + 1 < l->num_points; stage++)
	{
		int32_t dx = l->x[stage + 1] - l->x[stage];
		int32_t dy = l->y[stage + 1] - l->y[stage];

		wait_for_move();                 /* don't change the pen while the previous move is still running */
		set_pen(l->pen_down[stage]);
		start_segment(dx, dy);
	}

	wait_for_move();                     /* let the last segment finish */
	set_pen(false);
}

/**
  * Absolute step position of the point at `angle` (radians) on a circle around (cx, cy).
  * `radius` is in X steps. One X step covers roughly the same distance as ARC_XY_RATIO (2.533) Y steps,
  * so the Y offset is stretched by that ratio to make the circle round on paper instead of an ellipse.
  */
static void arc_point(int32_t cx, int32_t cy, float radius, float angle, int32_t *x, int32_t *y)
{
	*x = cx + (int32_t)lroundf(radius * cosf(angle));
	*y = cy + (int32_t)lroundf(radius * ARC_XY_RATIO * sinf(angle));
}

/**
  * Draw an arc around the centre (cx, cy), given in absolute steps (same units as x_pos / y_pos).
  *   radius:    in X steps (the Y axis is scaled by MAX_XY_RATIO automatically)
  *   start_deg: where the arc begins. 0 = +X, 90 = +Y
  *   sweep_deg: how far to go. Positive = counter-clockwise (+X towards +Y), negative = clockwise.
  *              360 or -360 draws a full circle.
  * The arc is drawn as straight chords, as many as needed to keep each chord within
  * ARC_MAX_ERROR X steps of the true curve. Moves there with the pen up, draws, and returns with the pen up.
  * Returns false (and moves nothing) if any part of the arc would leave the 0..MAX_X / 0..MAX_Y travel area.
  */
static bool draw_arc(int32_t cx, int32_t cy, float radius, float start_deg, float sweep_deg)
{
	if (radius <= 0.0f || sweep_deg == 0.0f)
		return false;

	float start = start_deg * (PI_F / 180.0f);
	float sweep = sweep_deg * (PI_F / 180.0f);
	float turns = fabsf(sweep) / (2.0f * PI_F);      /* fraction of a full circle */

	/* A chord spanning angle a strays radius * (1 - cos(a / 2)) from the arc at its middle.
	   Solve for the largest a that keeps that within ARC_MAX_ERROR. */
	float seg_angle = 2.0f * PI_F / (float)ARC_MIN_SEGS;
	if (radius > ARC_MAX_ERROR)
		seg_angle = 2.0f * acosf(1.0f - ARC_MAX_ERROR / radius);

	uint32_t segs     = (uint32_t)ceilf(fabsf(sweep) / seg_angle);
	uint32_t min_segs = (uint32_t)ceilf(turns * (float)ARC_MIN_SEGS);
	uint32_t max_segs = (uint32_t)ceilf(turns * (float)ARC_MAX_SEGS);
	if (segs < min_segs) segs = min_segs;
	if (segs > max_segs) segs = max_segs;
	if (segs == 0)       segs = 1;

	/* Check every corner before moving, so a too-big arc isn't half drawn and then cut off by the travel limits */
	int32_t x, y;
	for (uint32_t i = 0; i <= segs; i++)
	{
		arc_point(cx, cy, radius, start + sweep * (float)i / (float)segs, &x, &y);
		if (x < 0 || x > (int32_t)MAX_X || y < 0 || y > (int32_t)MAX_Y)
			return false;
	}

	/* Travel to the start of the arc with the pen up */
	arc_point(cx, cy, radius, start, &x, &y);
	wait_for_move();
	set_pen(false);
	start_segment(x - x_pos, y - y_pos);

	/* Each corner is computed as an absolute position and the move is measured from where the motors
	   actually are, so rounding to whole steps never builds up and a full circle closes on itself. */
	for (uint32_t i = 1; i <= segs; i++)
	{
		arc_point(cx, cy, radius, start + sweep * (float)i / (float)segs, &x, &y);

		wait_for_move();                 /* x_pos / y_pos are only final once the previous move is done */
		set_pen(true);
		start_segment(x - x_pos, y - y_pos);
	}

	wait_for_move();
	set_pen(false);
	return true;
}

/**
  * Draw a full circle around (cx, cy) in absolute steps, with `radius` in X steps.
  * Returns false (and moves nothing) if the circle doesn't fit inside the travel area.
  */
static bool draw_circle(int32_t cx, int32_t cy, float radius)
{
	return draw_arc(cx, cy, radius, 0.0f, 360.0f);
}

/**
  * Draw an equilateral triangle centred on (cx, cy) in absolute steps.
  *   side:      edge length in X steps (the Y axis is scaled by ARC_XY_RATIO automatically)
  *   point_deg: direction the tip points. 0 = +X (right), 90 = +Y (up), 180 = left, 270 = down
  * The corners sit on a circle of radius side / sqrt(3) around the centre, 120 degrees apart.
  * Returns false (and moves nothing) if any corner would leave the travel area.
  */
static bool draw_triangle(int32_t cx, int32_t cy, float side, float point_deg)
{
	if (side <= 0.0f)
		return false;

	float r     = side / sqrtf(3.0f);                /* centre-to-corner distance */
	float start = point_deg * (PI_F / 180.0f);
	float step  = 2.0f * PI_F / 3.0f;                /* 120 degrees between corners */

	int32_t x, y;
	for (uint32_t i = 0; i < 3; i++)
	{
		arc_point(cx, cy, r, start + step * (float)i, &x, &y);
		if (x < 0 || x > (int32_t)MAX_X || y < 0 || y > (int32_t)MAX_Y)
			return false;
	}

	/* Travel to the tip with the pen up */
	arc_point(cx, cy, r, start, &x, &y);
	wait_for_move();
	set_pen(false);
	start_segment(x - x_pos, y - y_pos);

	/* Draw the three edges, ending back at the tip (i = 3 wraps around to the first corner) */
	for (uint32_t i = 1; i <= 3; i++)
	{
		arc_point(cx, cy, r, start + step * (float)i, &x, &y);

		wait_for_move();
		set_pen(true);
		start_segment(x - x_pos, y - y_pos);
	}

	wait_for_move();
	set_pen(false);
	return true;
}

/**
  * Set a timer so it fires `freq` times per second.
  * With the normal 6 MHz tick, TIM1 (16-bit ARR) can't go slower than ~91.6 Hz.
  * If a slower speed is needed, the tick itself is slowed down by a whole-number factor.
  */
static void timer_set_freq(TIM_HandleTypeDef *htim, float freq, uint32_t max_arr)
{
	/* Slowest rate this timer can do with the 6 MHz tick (TIM1: ~91.6 Hz, TIM2: ~0.0014 Hz) */
	float min_freq = (float)TICK_FREQ / ((float)max_arr + 1.0f);

	uint32_t slow = 1;
	if (freq < min_freq)
		slow = (uint32_t)ceilf(min_freq / freq);   /* how many times slower the tick must be */

	float tick_freq = (float)TICK_FREQ / slow;

	__HAL_TIM_SET_PRESCALER(htim, 12U * slow - 1);
	__HAL_TIM_SET_AUTORELOAD(htim, (uint32_t)lroundf(tick_freq / freq) - 1);
	htim->Instance->EGR = TIM_EGR_UG;            /* apply the new prescaler now and restart the count at 0 */
}

/**
  * Start a relative move of (dx, dy) steps: set DIR pins, exact step counts,
  * and (possibly rounded) tick intervals. Does not touch the pen, so the same function
  * works for letter strokes, spacing between letters/words, and moving to a start position.
  * Call only while PUL pins are low. Completion is signalled by x_finished_stage / y_finished_stage.
  * This function returns as soon as the move starts; call wait_for_move() if you need it finished.
  */
static void start_segment(int32_t dx, int32_t dy)
{
	/* Safety net: never overwrite step counts/timers while the previous move is still running */
	wait_for_move();

	if (flag_turn_off)              /* supply is off: don't start anything new */
		return;

	HAL_GPIO_WritePin(GPIOA, X_DIR_PIN, (dx >= 0) ? POS_DIR : NEG_DIR);
	HAL_GPIO_WritePin(GPIOA, Y_DIR_PIN, (dy >= 0) ? POS_DIR : NEG_DIR);

	uint32_t adx = (uint32_t)abs(dx);
	uint32_t ady = (uint32_t)abs(dy);

	/* Step 1: each motor's frequency (Hz), same ratio logic as before */
	float x_freq = X_BASE_FREQ;
	float y_freq = Y_BASE_FREQ;

	if (adx > 0 && ady > 0)
	{
		float dy_dx_ratio = ((float)ady / (float)adx) / (MAX_XY_RATIO);

		if (dy_dx_ratio > 1.0f)
			y_freq = Y_BASE_FREQ * dy_dx_ratio;   /* Y speeds up */
		else
			x_freq = X_BASE_FREQ / dy_dx_ratio;   /* X speeds up */
	}

	/* Steps 2-3: how far over its limit is each moving motor? Slow both by the worst one. */
	float over = 1.0f;
	if (adx > 0) over = MAX(over, x_freq / X_MAX_FREQ);
	if (ady > 0) over = MAX(over, y_freq / Y_MAX_FREQ);

	x_freq /= over;
	y_freq /= over;

	/* Step 4: load the timers */
	x_steps_left = adx;
	y_steps_left = ady;

	if (adx > 0)
	{
		x_finished_stage = false;
		timer_set_freq(&htim1, x_freq, 0xFFFFU);       /* TIM1: 16-bit ARR */
	}

	if (ady > 0)
	{
		y_finished_stage = false;
		timer_set_freq(&htim2, y_freq, 0xFFFFFFFFU);   /* TIM2: 32-bit ARR */
	}

	HAL_Delay(50);

	if (flag_turn_off)              /* supply went off during the settle delay */
	{
		stop_motion();
		return;
	}

	if (!x_finished_stage) HAL_TIM_PWM_Start_IT(&htim1, TIM_CHANNEL_1);
	if (!y_finished_stage) HAL_TIM_PWM_Start_IT(&htim2, TIM_CHANNEL_1);
}

/* Temporary function that runs all the requested drawings
 * Will be replaced with UART input in main loop
 */
static void run_drawings(void)
{
	/* Move to the starting position with the pen up, and wait until both motors have arrived */
	set_pen(false);
	start_segment(1000, 8000);
	wait_for_move();

	write_word("Hello");
	write_space();
	write_word("World");

	draw_circle(2000, 5000, 800);
	draw_circle(2000, 5000, 600);
	draw_circle(2000, 5000, 400);

	/* Four equilateral triangles around the largest circle, each pointing away from it.
	   The base of each sits a small gap outside the circle; its centre is a further r / 2 out
	   (r / 2 is the distance from a triangle's centre to the middle of its base). */
	const float tri_side   = 300.0f;
	const float tri_gap    = 50.0f;
	const float tri_offset = 800.0f + tri_gap + (tri_side / sqrtf(3.0f)) / 2.0f;
	const float tri_dirs[] = {90.0f, 270.0f, 180.0f, 0.0f};   /* up, down, left, right */

	for (uint32_t i = 0; i < 4; i++)
	{
		int32_t tx, ty;
		arc_point(2000, 5000, tri_offset, tri_dirs[i] * (PI_F / 180.0f), &tx, &ty);
		draw_triangle(tx, ty, tri_side, tri_dirs[i]);
	}
}

/**
  * Handle the TIM1 / TIM2 reload flags: each one moves that motor one step.
  * Called from the main loop and continuously while waiting for a move.
  * Every TIM1 reload moves the X motor one step, and TIM2 moves the Y motor.
  */
static void handle_motor_flags(void)
{
	if (flag_x_step)
	{
		flag_x_step = false;

		if (x_steps_left > 0)            /* ignore a reload that arrives after the move has ended */
		{
			bool x_forward = (HAL_GPIO_ReadPin(GPIOA, X_DIR_PIN) == POS_DIR);

			/* Travel limits: refuse to step past MAX_X or below 0. Stop only the X timer, same as when its steps run out. */
			if ((x_forward && x_pos >= (int32_t)MAX_X) || (!x_forward && x_pos <= 0))
			{
				x_steps_left = 0;
			}
			else
			{
				HAL_GPIO_WritePin(GPIOA, X_PUL_PIN, GPIO_PIN_SET);
				HAL_GPIO_WritePin(GPIOA, X_PUL_PIN, GPIO_PIN_RESET);

				if (x_forward)
					x_pos++;
				else
					x_pos--;

				x_steps_left--;
			}

			if (x_steps_left == 0)
			{
				HAL_TIM_PWM_Stop_IT(&htim1, TIM_CHANNEL_1);
				x_finished_stage = true;
			}
		}
	}

	if (flag_y_step)
	{
		flag_y_step = false;

		if (y_steps_left > 0)            /* ignore a reload that arrives after the move has ended */
		{
			bool y_forward = (HAL_GPIO_ReadPin(GPIOA, Y_DIR_PIN) == POS_DIR);

			/* Travel limits: refuse to step past MAX_Y or below 0. Stop only the Y timer, same as when its steps run out. */
			if ((y_forward && y_pos >= (int32_t)MAX_Y) || (!y_forward && y_pos <= 0))
			{
				y_steps_left = 0;
			}
			else
			{
				HAL_GPIO_WritePin(GPIOA, Y_PUL_PIN, GPIO_PIN_SET);
				HAL_GPIO_WritePin(GPIOA, Y_PUL_PIN, GPIO_PIN_RESET);

				if (y_forward)
					y_pos++;
				else
					y_pos--;

				y_steps_left--;
			}

			if (y_steps_left == 0)
			{
				HAL_TIM_PWM_Stop_IT(&htim2, TIM_CHANNEL_1);
				y_finished_stage = true;
			}
		}
	}
}

/**
  * This interrupt triggers on every TIM1 and TIM2 ARR reload.
  * It only raises a flag; handle_motor_flags() does the actual step.
  */
void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim)
{
	if (htim->Instance == TIM1 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1)
		flag_x_step = true;

	if (htim->Instance == TIM2 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1)
		flag_y_step = true;
}

/*
 * This interrupt triggers whenever the machine turns on and off.
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (GPIO_Pin == POWER_PIN)
    {
        if (HAL_GPIO_ReadPin(GPIOA, POWER_PIN) == GPIO_PIN_SET)
        {
            // After rising edge (machine is now ON)
        		flag_turn_on = true;
        }
        else
        {
            // After falling edge (machine is now OFF)
        		flag_turn_off = true;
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
