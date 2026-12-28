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
#include "rc_input.h"
#include "ibus.h"
#include "esc.h"
#include <stdio.h>
#include <string.h>
#include "mpu6050.h"
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ESC_TEST_MOTOR_INDEX       0U
#define ESC_TEST_PULSE_US          1050U
#define ESC_TEST_DURATION_MS       3000U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart4;
UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_uart4_rx;

/* USER CODE BEGIN PV */

static bool esc_test_active = false;
static bool esc_test_switch_ready = false;
static uint32_t esc_test_start_ms = 0U;

#define RC_RECOVERY_HOLD_MS    1000U
#define ARM_SW_LOW_HOLD_MS      300U
#define ARM_SW_HIGH_HOLD_MS     200U

typedef enum {
    ARM_STATE_FAILSAFE_LOCKOUT = 0,
    ARM_STATE_DISARMED,
    ARM_STATE_ARMED
} ArmState_t;

static ArmState_t arm_state = ARM_STATE_FAILSAFE_LOCKOUT;

static bool esc_armed = false;
static bool arm_switch_seen_low = false;

static uint32_t valid_since_ms = 0U;
static bool valid_timer_running = false;

static uint32_t sw_low_since_ms = 0U;
static bool sw_low_timer_running = false;

static uint32_t arm_req_since_ms = 0U;
static bool arm_req_timer_running = false;

RC_Input_t rc_input;
IBUS_Data_t rc_data;
uint32_t last_print_ms = 0;
MPU6050_Data_t imu_data;
char msg[128];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_UART4_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */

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
  MX_DMA_Init();
  MX_USART2_UART_Init();
  MX_I2C1_Init();
  MX_UART4_Init();
  MX_TIM3_Init();




  /* USER CODE BEGIN 2 */


  /* Initialize ESC PWM outputs */
  if (ESC_Init(&htim3) != HAL_OK)
  {
      char *err = "ERROR: ESC TIM3 PWM init failed!\r\n";

      HAL_UART_Transmit(&huart2,
                        (uint8_t *)err,
                        strlen(err),
                        100);

      while (1)
      {
          HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
          HAL_Delay(150);
      }
  }




  /* Initialize MPU6050 */
  if (MPU6050_Init(&hi2c1) != HAL_OK)
  {
      char *err = "ERROR: MPU6050 initialization failed!\r\n";
      HAL_UART_Transmit(&huart2, (uint8_t*)err, strlen(err), 100);

      while (1)
      {
          HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
          HAL_Delay(500);
      }
  }

  /* Verify power management register */
  uint8_t reg_value = 0;
  HAL_StatusTypeDef status;

  status = HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR,
                            0x6B, I2C_MEMADD_SIZE_8BIT,
                            &reg_value, 1, 100);

  sprintf(msg, "PWR_MGMT_1: Status=%d, Value=0x%02X\r\n",
          status, reg_value);
  HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), 100);

  /* Verify accelerometer and gyroscope configuration */
  uint8_t accel_config = 0;
  uint8_t gyro_config = 0;

  HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR,
                   0x1C, I2C_MEMADD_SIZE_8BIT,
                   &accel_config, 1, 100);

  HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR,
                   0x1B, I2C_MEMADD_SIZE_8BIT,
                   &gyro_config, 1, 100);

  sprintf(msg, "ACCEL_CONFIG = 0x%02X\r\n", accel_config);
  HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), 100);

  sprintf(msg, "GYRO_CONFIG = 0x%02X\r\n", gyro_config);
  HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), 100);

  /* Calibrate gyroscope using 500 samples */
  if (MPU6050_CalibrateGyro(&hi2c1, &imu_data, 500) != HAL_OK)
  {
      char *err = "ERROR: Gyroscope calibration failed!\r\n";
      HAL_UART_Transmit(&huart2, (uint8_t*)err, strlen(err), 100);

      while (1)
      {
          HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
          HAL_Delay(500);
      }
  }


  if (IBUS_Init(&huart4, &rc_data) != HAL_OK)
    {
        char *err = "ERROR: IBUS DMA init failed!\r\n";

        HAL_UART_Transmit(&huart2, (uint8_t *)err,
                          strlen(err), 100);

        while (1)
        {
            HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
            HAL_Delay(250);
        }
    }


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

	  IBUS_Update(&rc_data);
	  RC_Input_Update(&rc_data, &rc_input);


	  /* ESC arming safety interlock */
	  uint32_t now_ms = HAL_GetTick();

	  /* Priority 1: RC loss immediately enters failsafe lockout */
	  if (!rc_input.valid)
	  {
	      arm_state = ARM_STATE_FAILSAFE_LOCKOUT;
	      esc_armed = false;
	      arm_switch_seen_low = false;

	      valid_timer_running = false;
	      sw_low_timer_running = false;
	      arm_req_timer_running = false;

	      ESC_StopAll();
	  }
	  else
	  {
	      switch (arm_state)
	      {
	          case ARM_STATE_FAILSAFE_LOCKOUT:

	              esc_armed = false;
	              arm_switch_seen_low = false;
	              sw_low_timer_running = false;
	              arm_req_timer_running = false;

	              ESC_StopAll();

	              if (!valid_timer_running)
	              {
	                  valid_since_ms = now_ms;
	                  valid_timer_running = true;
	              }
	              else if ((now_ms - valid_since_ms) >= RC_RECOVERY_HOLD_MS)
	              {
	                  arm_state = ARM_STATE_DISARMED;
	              }

	              break;

	          case ARM_STATE_DISARMED:

	              esc_armed = false;
	              ESC_StopAll();

	              if (!rc_input.switch_a)
	              {
	                  arm_req_timer_running = false;

	                  if (!sw_low_timer_running)
	                  {
	                      sw_low_since_ms = now_ms;
	                      sw_low_timer_running = true;
	                  }
	                  else if ((now_ms - sw_low_since_ms) >= ARM_SW_LOW_HOLD_MS)
	                  {
	                      arm_switch_seen_low = true;
	                  }
	              }
	              else
	              {
	                  sw_low_timer_running = false;

	                  if (arm_switch_seen_low)
	                  {
	                      if (rc_input.throttle <= 0.02f)
	                      {
	                          if (!arm_req_timer_running)
	                          {
	                              arm_req_since_ms = now_ms;
	                              arm_req_timer_running = true;
	                          }
	                          else if ((now_ms - arm_req_since_ms) >= ARM_SW_HIGH_HOLD_MS)
	                          {
	                              arm_state = ARM_STATE_ARMED;
	                              esc_armed = true;
	                              arm_switch_seen_low = false;
	                              arm_req_timer_running = false;
	                          }
	                      }
	                      else
	                      {
	                          arm_switch_seen_low = false;
	                          arm_req_timer_running = false;
	                      }
	                  }
	                  else
	                  {
	                      arm_req_timer_running = false;
	                  }
	              }

	              break;

	          case ARM_STATE_ARMED:

	              if (!rc_input.switch_a)
	              {
	                  arm_state = ARM_STATE_DISARMED;
	                  esc_armed = false;
	                  arm_switch_seen_low = false;

	                  sw_low_since_ms = now_ms;
	                  sw_low_timer_running = true;
	                  arm_req_timer_running = false;

	                  ESC_StopAll();
	              }

	              break;

	          default:

	              arm_state = ARM_STATE_FAILSAFE_LOCKOUT;
	              esc_armed = false;
	              arm_switch_seen_low = false;

	              valid_timer_running = false;
	              sw_low_timer_running = false;
	              arm_req_timer_running = false;

	              ESC_StopAll();

	              break;
	      }
	  }
	  /* Controlled individual motor test */

	  if (!esc_armed || !rc_input.valid)
	  {
	      esc_test_active = false;
	      esc_test_switch_ready = !rc_input.switch_b;

	      ESC_StopAll();
	  }
	  else
	  {
	      /* SW_B OFF: prepare for a new test */
	      if (!rc_input.switch_b)
	      {
	          esc_test_switch_ready = true;
	          esc_test_active = false;
	      }

	      /* SW_B ON: trigger one test */
	      else if (esc_test_switch_ready && !esc_test_active)
	      {
	          if (rc_input.throttle <= 0.02f)
	          {
	              esc_test_active = true;
	              esc_test_start_ms = now_ms;
	          }

	          esc_test_switch_ready = false;
	      }

	      /* Stop after one second or if throttle increases */
	      if (esc_test_active &&
	          ((now_ms - esc_test_start_ms) >= ESC_TEST_DURATION_MS ||
	           rc_input.throttle > 0.02f))
	      {
	          esc_test_active = false;
	      }

	      ESC_StopAll();

	      /* Activate all four motors simultaneously */
	      if (esc_test_active)
	      {
	          ESC_WriteAll(
	              ESC_TEST_PULSE_US,
	              ESC_TEST_PULSE_US,
	              ESC_TEST_PULSE_US,
	              ESC_TEST_PULSE_US
	          );
	      }
	  }


	  // Read MPU6050 sensor data
	/*   if (MPU6050_ReadAll(&hi2c1, &imu_data) == HAL_OK)
    {
        // Convert sensor readings into text
        int len = snprintf(msg, sizeof(msg),
            "AX:%.2f AY:%.2f AZ:%.2f | GX:%.1f GY:%.1f GZ:%.1f\r\n",
            imu_data.accel_g[0],
            imu_data.accel_g[1],
            imu_data.accel_g[2],
            imu_data.gyro_dps[0],
            imu_data.gyro_dps[1],
            imu_data.gyro_dps[2]);

        // Send the formatted data through UART
        if (len > 0 && len < (int)sizeof(msg))
        {
            HAL_UART_Transmit(&huart2, (uint8_t*)msg, (uint16_t)len, 100);
        }
    }
    else
    {
        const char *err = "ERROR: MPU6050 read failed!\r\n";
        HAL_UART_Transmit(&huart2, (uint8_t*)err, strlen(err), 100);
    }*/

    if (HAL_GetTick() - last_print_ms >= 200)
    {
        last_print_ms = HAL_GetTick();

        char rc_msg[120];

        int len = snprintf(rc_msg, sizeof(rc_msg),
        		"CH1:%4u CH2:%4u CH3:%4u CH4:%4u CH5:%4u CH6:%4u | FAIL:%d | DMA:%u | UART_ERR:%u\r\n",
				rc_data.ch[0], rc_data.ch[1], rc_data.ch[2],
				rc_data.ch[3], rc_data.ch[4], rc_data.ch[5],
				rc_data.failsafe,
				(unsigned int)__HAL_DMA_GET_COUNTER(huart4.hdmarx),
				(unsigned int)huart4.ErrorCode);

        if (len > 0 && len < (int)sizeof(rc_msg))
        {
            HAL_UART_Transmit(&huart2, (uint8_t *)rc_msg, len, 100);
        }

        char processed_msg[150];

        int processed_len = snprintf(processed_msg, sizeof(processed_msg),
        	"ROLL:%.2f PITCH:%.2f THROTTLE:%.2f YAW:%.2f SW_A:%d SW_B:%d VALID:%d ARMED:%d STATE:%d\r\n",
            rc_input.roll,
            rc_input.pitch,
            rc_input.throttle,
            rc_input.yaw,
            rc_input.switch_a,
            rc_input.switch_b,
            rc_input.valid,
			esc_armed,
			(int)arm_state);

        if (processed_len > 0 && processed_len < (int)sizeof(processed_msg))
        {
            HAL_UART_Transmit(&huart2, (uint8_t *)processed_msg,
                              (uint16_t)processed_len, 100);
        }

        int esc_len = snprintf(msg, sizeof(msg),
            "ESC M1:%lu M2:%lu M3:%lu M4:%lu\r\n",
            (unsigned long)__HAL_TIM_GET_COMPARE(&htim3, TIM_CHANNEL_1),
            (unsigned long)__HAL_TIM_GET_COMPARE(&htim3, TIM_CHANNEL_2),
            (unsigned long)__HAL_TIM_GET_COMPARE(&htim3, TIM_CHANNEL_3),
            (unsigned long)__HAL_TIM_GET_COMPARE(&htim3, TIM_CHANNEL_4));

        if (esc_len > 0 && esc_len < (int)sizeof(msg))
        {
            HAL_UART_Transmit(&huart2, (uint8_t *)msg,
                              (uint16_t)esc_len, 100);
        }

    }

    // Wait 200 milliseconds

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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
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
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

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
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 83;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 2499;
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
  sConfigOC.Pulse = 1000;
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
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief UART4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART4_Init(void)
{

  /* USER CODE BEGIN UART4_Init 0 */

  /* USER CODE END UART4_Init 0 */

  /* USER CODE BEGIN UART4_Init 1 */

  /* USER CODE END UART4_Init 1 */
  huart4.Instance = UART4;
  huart4.Init.BaudRate = 115200;
  huart4.Init.WordLength = UART_WORDLENGTH_8B;
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Parity = UART_PARITY_NONE;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART4_Init 2 */

  /* USER CODE END UART4_Init 2 */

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
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);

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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    IBUS_OnUartError(huart);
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
