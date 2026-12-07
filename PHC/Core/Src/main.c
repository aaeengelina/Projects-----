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
#include "encoder.h"
#include "stm32f1xx_hal.h"
#include "mpu6050.h"
#include "oled.h"
#include "balance.h"
#include "tb6612.h"
#include <stdio.h>
#include <stdarg.h>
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
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART3_UART_Init(void);
extern TB6612_Device_t g_tb6612;
extern Balance_t g_bal;
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* Startup only: control interrupts and motors have not been enabled yet. */
static void UART_Startup_Print(const char *format, ...)
{
  char message[192];
  va_list args;
  va_start(args, format);
  int length = vsnprintf(message, sizeof(message), format, args);
  va_end(args);
  if (length > 0 && length < (int)sizeof(message))
  {
    (void)HAL_UART_Transmit(&huart3, (uint8_t *)message, (uint16_t)length, 100U);
  }
}

static void MPU6050_ReportConfig(void)
{
  /* Read after calibration, so diagnostics cannot affect its sample timing. */
  uint8_t config[4]; /* SMPLRT_DIV, CONFIG, GYRO_CONFIG, ACCEL_CONFIG */
  uint8_t power[2]; /* PWR_MGMT_1, PWR_MGMT_2 */
  HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR,
      SMPLRT_DIV_REG, I2C_MEMADD_SIZE_8BIT, config, sizeof(config), 100U);
  if (status != HAL_OK)
  {
    UART_Startup_Print("MPU6050 config read FAIL: reg=0x19,hal=%u,error=0x%08lX\r\n",
        (unsigned int)status, (unsigned long)HAL_I2C_GetError(&hi2c1));
    return;
  }
  status = HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, PWR_MGMT_1_REG,
      I2C_MEMADD_SIZE_8BIT, power, sizeof(power), 100U);
  if (status != HAL_OK)
  {
    UART_Startup_Print("MPU6050 config read FAIL: reg=0x6B,hal=%u,error=0x%08lX\r\n",
        (unsigned int)status, (unsigned long)HAL_I2C_GetError(&hi2c1));
    return;
  }
  UART_Startup_Print("MPU6050 config: div=0x%02X,dlpf=0x%02X,gyro=0x%02X,accel=0x%02X,pwr1=0x%02X,pwr2=0x%02X\r\n",
      (unsigned int)config[0], (unsigned int)config[1], (unsigned int)config[2],
      (unsigned int)config[3], (unsigned int)power[0], (unsigned int)power[1]);
}

static void MPU6050_ReportStartup(const char *phase, HAL_StatusTypeDef status)
{
  MPU6050_StartupDiagnostic diagnostic = MPU6050_GetStartupDiagnostic();
  UART_Startup_Print("MPU6050 %s %s: addr7=0x%02X,who=0x%02X,reason=%s\r\n",
      phase, status == HAL_OK ? "OK" : "FAIL",
      (unsigned int)(MPU6050_ADDR >> 1), (unsigned int)diagnostic.who_am_i,
      diagnostic.reason);
  if (status != HAL_OK)
  {
    UART_Startup_Print("  axis=%c,value=%.4f,limit=%.4f\r\n",
        diagnostic.axis, (double)diagnostic.value, (double)diagnostic.limit);
  }
  UART_Startup_Print("  last_failed_i2c_status=%u,error=0x%08lX,reg=0x%02X\r\n",
      (unsigned int)diagnostic.hal_status, (unsigned long)diagnostic.i2c_error,
      (unsigned int)diagnostic.reg);
  if (diagnostic.attempts != 0U)
  {
    /* Print after acquisition so UART output cannot stretch calibration samples. */
    UART_Startup_Print("  attempts=%lu,valid=%lu,read_fail=%lu,elapsed_ms=%lu\r\n",
        (unsigned long)diagnostic.attempts, (unsigned long)diagnostic.sample_count,
        (unsigned long)diagnostic.read_failures, (unsigned long)diagnostic.elapsed_ms);
    UART_Startup_Print("  last_accel_g=[%.4f,%.4f,%.4f],norm_g=%.4f\r\n",
        (double)diagnostic.last_accel_g[0], (double)diagnostic.last_accel_g[1],
        (double)diagnostic.last_accel_g[2], (double)diagnostic.last_accel_norm_g);
    if (diagnostic.sample_count >= 2U)
    {
      UART_Startup_Print("  gyro_mean_dps=[%.4f,%.4f,%.4f]\r\n",
          (double)diagnostic.gyro_mean_dps[0], (double)diagnostic.gyro_mean_dps[1],
          (double)diagnostic.gyro_mean_dps[2]);
      UART_Startup_Print("  gyro_stddev_dps=[%.4f,%.4f,%.4f]\r\n",
          (double)diagnostic.gyro_stddev_dps[0], (double)diagnostic.gyro_stddev_dps[1],
          (double)diagnostic.gyro_stddev_dps[2]);
      UART_Startup_Print("  accel_stddev_g=[%.4f,%.4f,%.4f]\r\n",
          (double)diagnostic.accel_stddev_g[0], (double)diagnostic.accel_stddev_g[1],
          (double)diagnostic.accel_stddev_g[2]);
    }
  }
}

/* 仅在主循环调用；缓冲区由 USART3 中断读取，发送完成前不能改写。 */
static void UART_Debug_Update(void)
{
  static char tx_buffer[320];
  static uint32_t last_send_tick = 0;
  uint32_t now = HAL_GetTick();

  if ((uint32_t)(now - last_send_tick) < 100U)
  {
    return;
  }
  last_send_tick = now;
  if (huart3.gState != HAL_UART_STATE_READY)
  {
    return; /* 上一行尚未发送完成，本次跳过。 */
  }

  /* 读取 TIM4 保存的同一次控制记录，避免“新角度 + 旧 PWM”。 */
  uint32_t saved_mask = __get_PRIMASK();
  __disable_irq();
  BalanceTelemetry_t telemetry = Balance_GetTelemetry();
  uint32_t pwm_a = __HAL_TIM_GET_COMPARE(g_tb6612.motor_a.htim, g_tb6612.motor_a.channel);
  uint32_t pwm_b = __HAL_TIM_GET_COMPARE(g_tb6612.motor_b.htim, g_tb6612.motor_b.channel);
  uint32_t control_count = tim4_callback_count;
  unsigned int stby = HAL_GPIO_ReadPin(g_tb6612.stby_port, g_tb6612.stby_pin) == GPIO_PIN_SET;
  __set_PRIMASK(saved_mask);
  now = HAL_GetTick();

  int length = snprintf(tx_buffer, sizeof(tx_buffer),
      "pitch=%.2f,gyro=%.2f,ref=%.2f,pwm_cmd=%.0f,run=%u,valid=%u,age_ms=%lu,"
      "stop=%s,trip_pitch=%.2f,trip_age_ms=%lu,tim4=%lu,pwm_a=%lu,pwm_b=%lu,stby=%u\r\n",
      (double)telemetry.pitch_deg, (double)telemetry.gyro_dps,
      (double)telemetry.theta_ref, (double)telemetry.pwm_cmd,
      (unsigned int)telemetry.run, (unsigned int)telemetry.valid,
      (unsigned long)(now - telemetry.sample_tick),
      Balance_StopReasonName(telemetry.stop_reason), (double)telemetry.stop_pitch_deg,
      (unsigned long)telemetry.stop_sample_age_ms, (unsigned long)control_count,
      (unsigned long)pwm_a, (unsigned long)pwm_b, stby);
  if (length > 0 && length < (int)sizeof(tx_buffer))
  {
    /* 调试输出失败时丢弃本行，不等待、不重试阻塞控制。 */
    (void)HAL_UART_Transmit_IT(&huart3, (uint8_t *)tx_buffer, (uint16_t)length);
  }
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
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM1_Init();
  MX_TIM4_Init();
  MX_USART3_UART_Init();
  OLED_Init();
   
  /* USER CODE BEGIN 2 */
    static const uint8_t startup_message[] = "PHC USART3 ready; keep still for gyro calibration.\r\n";
    /* 此时控制中断尚未启动，可以使用有超时的阻塞发送。 */
    (void)HAL_UART_Transmit(&huart3, (uint8_t *)startup_message,
                            sizeof(startup_message) - 1U, 20U);
    OLED_ShowString(0, 0,"GX");
    OLED_ShowString(1,0 ,"GY");
    OLED_ShowString(2, 0,"GZ");
    OLED_ShowString(3, 0,"Temp");
    Encoder_Speed_Init();
    if (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK)
    {
      Error_Handler();
    }
    if (HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK)
    {
      Error_Handler();
    }
    // 校准仅在启动时执行，此时尚未使能电机或启动控制中断。
    HAL_StatusTypeDef mpu_status = MPU6050_Init();
    if (mpu_status != HAL_OK)
    {
      MPU6050_ReportStartup("init", mpu_status);
      Error_Handler();
    }
    /* Defer all new UART traffic until calibration has finished. */
    mpu_status = MPU6050_CalibrateGyro();
    UART_Startup_Print("MPU6050 init OK\r\n");
    MPU6050_ReportStartup("calibration", mpu_status);
    MPU6050_ReportConfig();
    if (mpu_status != HAL_OK)
    {
      Error_Handler();
    }
      g_bal.upright=(PID_t){ 
        .kp = 20.0f,
        .ki = 0.0f,
        .kd = 0.5f,
        .integral_max = 7199.0f,
        .output_max = PWM_MAX * 0.95f,
        .use_measure_deriv = 1
    };
    g_bal.theta_ref = ANGLE_TRIM_DEG;
    // 先取得一组真实姿态，避免 TIM4 使用尚未初始化的角度。
    if (MPU6050_ReadData() != HAL_OK)
    {
      static const uint8_t error_message[] = "ERROR: first MPU6050 sample failed.\r\n";
      (void)HAL_UART_Transmit(&huart3, (uint8_t *)error_message,
                              sizeof(error_message) - 1U, 20U);
      Error_Handler();
    }
    TB6612_Init(&g_tb6612);
    UART_Startup_Print("MOTOR TIM1: CR1=0x%04lX,CCER=0x%04lX,BDTR=0x%04lX\r\n",
        (unsigned long)htim1.Instance->CR1, (unsigned long)htim1.Instance->CCER,
        (unsigned long)htim1.Instance->BDTR);
    g_bal.upright.flag = 1;
    if (HAL_TIM_Base_Start_IT(&htim4) != HAL_OK)
    {
      TB6612_Enable(&g_tb6612, 0);
      Error_Handler();
    }
    uint32_t last_sample_tick = HAL_GetTick();
    uint32_t last_display_tick = last_sample_tick;
    uint32_t last_oled_step_tick = last_sample_tick;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - last_sample_tick) >= 10U)
    {
      last_sample_tick = now;
      // 失败时驱动会将控制快照标为无效，TIM4 随后执行刹车。
      MPU6050_ReadData();
    }
    UART_Debug_Update();
    now = HAL_GetTick();
    if ((uint32_t)(now - last_display_tick) >= 200U)
    {
      last_display_tick = now;
      OLED_QueueFloat(0, 4, MyData.Gyro_X, 1);
      OLED_QueueFloat(1, 4, MyData.Gyro_Y, 1);
      OLED_QueueFloat(2, 4, MyData.Gyro_Z, 1);
      OLED_QueueFloat(3, 4, MyData.Temp, 1);
    }
    // 优先完成 10ms 采样，仅在下次采样前至少剩 4ms 时处理一小段显示。
    now = HAL_GetTick();
    if (now != last_oled_step_tick &&
        (uint32_t)(now - last_sample_tick) < 6U)
    {
      last_oled_step_tick = now;
      OLED_Process();
    }
  /* USER CODE END 3 */
}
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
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
  hi2c1.Init.ClockSpeed = 400000;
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
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 7199;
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
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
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
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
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
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 7199;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 99;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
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
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_RESET);

  /*Configure GPIO pins : PB12 PB13 PB14 PB15 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PA10 */
  GPIO_InitStruct.Pin = GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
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
