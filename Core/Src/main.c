/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    main.c
 * @brief   Single-axis BerryGPS-IMUv4 controller
 * @details STM32G474RE, single-axis ground test.
 ******************************************************************************
 */
/* USER CODE END Header */

#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include <stdio.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <ctype.h>
#include <math.h>

#include "berry.h"
#include "control.h"
#include "calibration.h"

/* USER CODE END Includes */

/* Private variables ---------------------------------------------------------*/

I2C_HandleTypeDef hi2c1;
UART_HandleTypeDef hlpuart1;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */

static uint8_t rx;
static volatile int request;
static volatile bool uartFault;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/

void SystemClock_Config(void);

static void MX_GPIO_Init(void);
static void MX_LPUART1_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM3_Init(void);

/* USER CODE BEGIN PFP */

static void setAllNeutral(void);
static void resetIntegrals(void);

/* USER CODE END PFP */

/* USER CODE BEGIN 0 */

/* ============================================================
 * UART ERROR CALLBACK
 * ============================================================ */

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
  if (uart == &hlpuart1)
  {
    uartFault = true;
  }
}

/* ============================================================
 * UART RECEIVE CALLBACK
 *
 * Available commands:
 *
 * RUN  or R : Enable reaction wheel control
 * STOP or S : Disable reaction wheel control
 * ============================================================ */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
  static char line[8];
  static unsigned n;

  if (uart != &hlpuart1)
  {
    return;
  }

  if (rx == '\r' || rx == '\n')
  {
    line[n] = 0;

    if (!strcmp(line, "STOP") || !strcmp(line, "S"))
    {
      request = -1;
    }
    else if (request >= 0 &&
            (!strcmp(line, "RUN") || !strcmp(line, "R")))
    {
      request = 1;
    }

    n = 0;
  }
  else if (n < sizeof line - 1)
  {
    line[n++] = (char)toupper(rx);
  }

  /* Enable reception of next character */

  if (HAL_UART_Receive_IT(uart, &rx, 1) != HAL_OK)
  {
    uartFault = true;
  }
}

/* ============================================================
 * FAULT HANDLER
 *
 * Return all ESC channels to neutral when a detected fault
 * occurs. A manual reset is required to restart.
 * ============================================================ */

static void fault(const char *why)
{
  setAllNeutral();

  HAL_GPIO_WritePin(LD2_GPIO_Port,
                    LD2_Pin,
                    GPIO_PIN_RESET);

  serialPrintf("FAULT %s - neutral, reset required\r\n",
               why);

  Error_Handler();
}

/* USER CODE END 0 */

/**
 * @brief  Application entry point.
 * @retval int
 */

int main(void)
{
  /* MCU Configuration ---------------------------------------*/

  /* Reset peripherals and initialize HAL */

  HAL_Init();

  /* Configure system clock to 170 MHz */

  SystemClock_Config();

  /* Initialize configured peripherals */

  MX_GPIO_Init();
  MX_LPUART1_UART_Init();
  MX_I2C1_Init();
  MX_TIM3_Init();

  /* USER CODE BEGIN 2 */

  /* ==========================================================
   * STEP 1: INITIALIZE ESC PWM OUTPUTS
   *
   * TIM3_CH1 -> PA6 -> X-axis
   * TIM3_CH2 -> PA7 -> Y-axis
   * TIM3_CH3 -> PB0 -> Z-axis
   *
   * Neutral PWM = 1500 us
   * ========================================================== */

  setAllNeutral();

  for (int i = 0; i < 3; i++)
  {
    if (HAL_TIM_PWM_Start(&htim3,
                          ax[i].tim_ch) != HAL_OK)
    {
      Error_Handler();
    }
  }

  /* Select active reaction wheel axis from control.h */

  Axis_t *a = &ax[ACTIVE_AXIS];

  serialPrintf("Berry MARG %s. Neutral. Keep still.\r\n",
               a->name);

  /* ==========================================================
   * STEP 2: INITIALIZE BERRYGPS-IMUV4
   *
   * LSM6DSL:
   *   Accelerometer and gyroscope
   *
   * LIS3MDL:
   *   Magnetometer
   *
   * Communication:
   *   I2C1
   * ========================================================== */

  if (!berry_init(&hi2c1))
  {
    fault("LSM6DSL or LIS3MDL");
  }

  /* Hold ESC outputs at neutral for 5 seconds */

  HAL_Delay(PWM_ARM_HOLD_MS);

  /* ==========================================================
   * STEP 3: ACCELEROMETER AND MAGNETOMETER CALIBRATION
   *
   * CALIBRATE = 1:
   *   Run six-position accelerometer calibration.
   *   Run magnetometer rotation calibration.
   *   Print calibration constants over UART.
   *
   * CALIBRATE = 0:
   *   Use saved calibration constants.
   *
   * Configuration is available in calibration.h
   * ========================================================== */

  if (CALIBRATE)
  {
    if (!wizard())
    {
      fault("calibration range, motion or bus");
    }

    serialPrintf(
        "Copy values to calibration.h, "
        "set CALIBRATE 0 and rebuild.\r\n");

    /* Remain neutral after completing calibration */

    for (;;)
    {
      HAL_Delay(1000);
    }
  }

  /* ==========================================================
   * STEP 4: AUTOMATIC GYROSCOPE CALIBRATION
   *
   * Keep CubeSat stationary.
   *
   * Calculate zero-rate bias for X, Y and Z gyroscope axes.
   * ========================================================== */

  if (!gyro_zero())
  {
    fault("gyro calibration");
  }

  /* ==========================================================
   * STEP 5: INITIALIZE MADGWICK SENSOR FUSION
   *
   * Sample contains:
   *
   * s.a[0], s.a[1], s.a[2] -> Accelerometer in g
   * s.g[0], s.g[1], s.g[2] -> Gyroscope in deg/s
   * s.m[0], s.m[1], s.m[2] -> Magnetometer in uT
   *
   * Quaternion format:
   *
   * q[0] = qw
   * q[1] = qx
   * q[2] = qy
   * q[3] = qz
   * ========================================================== */

  Sample s;

  float q[4];
  float target[4] = {0};
  float ref[4];

  /* Read calibrated sensor measurements and initialize
   * quaternion using accelerometer and magnetometer.
   */

  if (!calibrated(&s) || !seed(q, &s))
  {
    fault("initial attitude");
  }

  /* Store initial magnetic field magnitude */

  float field = norm3(s.m);

  uint32_t last = HAL_GetTick();
  uint32_t start = last;
  uint32_t previous = last;

  /* ==========================================================
   * STEP 6: CAPTURE INITIAL ATTITUDE
   *
   * Allow Madgwick filter to settle for 2 seconds.
   *
   * Capture 20 quaternion samples at approximately
   * 50 ms intervals.
   *
   * Average the quaternions with consistent signs.
   *
   * This becomes the desired attitude of the CubeSat.
   * ========================================================== */

  for (int count = 0; count < 20;)
  {
    /* Read calibrated accelerometer, gyro and magnetometer */

    if (!calibrated(&s) || norm3(s.g) > 2)
    {
      fault("hold still");
    }

    uint32_t now = HAL_GetTick();

    /* Update Madgwick quaternion */

    if (!madgwick(q,
                  &s,
                  (now - last) * 0.001f,
                  BETA))
    {
      fault("capture");
    }

    last = now;

    /* Wait for filter settling and sample interval */

    if (now - start < 2000 ||
        now - previous < 50)
    {
      continue;
    }

    previous = now;

    /* Store first quaternion as sign reference */

    if (!count)
    {
      memcpy(ref, q, sizeof ref);
    }

    /* Calculate quaternion dot product */

    float dot = 0;

    for (int i = 0; i < 4; i++)
    {
      dot += ref[i] * q[i];
    }

    /* Ensure all quaternion samples belong to
     * the same quaternion hemisphere.
     */

    for (int i = 0; i < 4; i++)
    {
      target[i] += (dot < 0 ? -q[i] : q[i]);
    }

    count++;
  }

  /* ==========================================================
   * NORMALIZE DESIRED QUATERNION
   * ========================================================== */

  float n = 0;

  for (int i = 0; i < 4; i++)
  {
    n += target[i] * target[i];
  }

  /* Reject unstable initial attitude */

  if (!(n > 390))
  {
    fault("unstable attitude");
  }

  for (int i = 0; i < 4; i++)
  {
    target[i] /= sqrtf(n);
  }

  /* ==========================================================
   * STEP 7: INITIALIZE UART COMMAND RECEPTION
   *
   * Motor control remains disabled until RUN is received.
   * ========================================================== */

  bool enabled = false;

  serialPrintf("READY STOPPED. RUN/R or STOP/S + Enter\r\n");

  __HAL_UART_SEND_REQ(&hlpuart1,
                      UART_RXDATA_FLUSH_REQUEST);

  __HAL_UART_CLEAR_OREFLAG(&hlpuart1);

  if (HAL_UART_Receive_IT(&hlpuart1,
                          &rx,
                          1) != HAL_OK)
  {
    fault("UART");
  }

  /* Initialize controller timing */

  uint32_t ctrl = last;

  /* USER CODE END 2 */

  /* Infinite loop */

  /* USER CODE BEGIN WHILE */

  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    /* ========================================================
     * STEP 8: READ CALIBRATED SENSOR DATA
     *
     * Accelerometer: 104 Hz
     * Gyroscope:     104 Hz
     * Magnetometer:   80 Hz
     * ======================================================== */

    if (!calibrated(&s))
    {
      fault("sensor range or bus");
    }

    uint32_t now = HAL_GetTick();

    /* ========================================================
     * SENSOR AND COMMUNICATION FAULT DETECTION
     *
     * Check:
     *   UART communication errors
     *   Excessive sample interval
     *   Magnetic field magnitude changes above 25 percent
     * ======================================================== */

    if (uartFault ||
        now - last > 30 ||
        fabsf(norm3(s.m) / field - 1) > 0.25f)
    {
      fault("UART, timing or magnetic disturbance");
    }

    /* ========================================================
     * STEP 9: MADGWICK 9-AXIS SENSOR FUSION
     *
     * Inputs:
     *   Calibrated accelerometer
     *   Calibrated gyroscope
     *   Calibrated magnetometer
     *   Measured sample interval
     *
     * Output:
     *   Updated quaternion q[4]
     * ======================================================== */

    if (!madgwick(q,
                  &s,
                  (now - last) * 0.001f,
                  BETA))
    {
      fault("fusion");
    }

    last = now;

    /* ========================================================
     * STEP 10: PROCESS SERIAL COMMANDS
     * ======================================================== */

    __disable_irq();

    int cmd = request;

    request = 0;

    __enable_irq();

    if (cmd)
    {
      enabled = cmd > 0;

      resetIntegrals();

      setAllNeutral();
    }

    /* ========================================================
     * STEP 11: CONTROL LOOP TIMING
     *
     * Control interval = 100 ms
     * Nominal control frequency = 10 Hz
     *
     * Madgwick fusion continues running between
     * controller updates.
     * ======================================================== */

    if (now - ctrl < CTRL_DT_MS)
    {
      continue;
    }

    float dt = (now - ctrl) * 0.001f;

    ctrl = now;

    /* ========================================================
     * STEP 12: QUATERNION ERROR CALCULATION
     *
     * Original BNO08x quaternion error algorithm.
     *
     * q      = Current attitude quaternion
     * target = Desired attitude quaternion
     * e[0]   = X-axis error in degrees
     * e[1]   = Y-axis error in degrees
     * e[2]   = Z-axis error in degrees
     * ======================================================== */

    float e[3];

    quatError(q, target, e);

    /* Select active axis error and angular velocity */

    float error = e[ACTIVE_AXIS];

    float rate = s.g[ACTIVE_AXIS];

    /* ========================================================
     * STEP 13: ORIENTATION STATUS LED
     *
     * LED ON  : Absolute error below 0.5 degree
     * LED OFF : Absolute error at or above 0.5 degree
     * ======================================================== */

    HAL_GPIO_WritePin(
        LD2_GPIO_Port,
        LD2_Pin,
        fabsf(error) < ORIENTATION_LED_TOL_DEG
            ? GPIO_PIN_SET
            : GPIO_PIN_RESET);

    /* ========================================================
     * STEP 14: ORIGINAL BNO08x CONTROL ALGORITHM
     *
     * Controller:
     *
     * u = Kp * error
     *   + Kd * angular_velocity
     *   + Ki * integral
     *
     * Default parameters:
     *
     * Kp = 2.0
     * Kd = 0.0
     * Ki = 0.0
     *
     * Integral limit = +/-50
     *
     * The positive gyro term follows the original
     * BNO08x controller.
     * ======================================================== */

    int pwm = PWM_STOP;

    if (enabled)
    {
      /* Calculate and limit integral term */

      a->integral = fminf(
          INTEGRAL_LIMIT,
          fmaxf(-INTEGRAL_LIMIT,
                a->integral + error * dt));

      /* Calculate controller output */

      float ctl = a->Kp * error
                + a->Kd * rate
                + a->Ki * a->integral;

      /* Convert controller output to ESC PWM */

      pwm = controlToPWM(ctl, error, a);
    }

    /* ========================================================
     * STEP 15: UPDATE REACTION WHEEL PWM
     *
     * Minimum PWM = 1000 us
     * Neutral PWM = 1500 us
     * Maximum PWM = 2000 us
     *
     * Only the selected axis is updated.
     * ======================================================== */

    __HAL_TIM_SET_COMPARE(&htim3,
                          a->tim_ch,
                          pwm);

    /* ========================================================
     * STEP 16: SERIAL TELEMETRY
     *
     * E   = Orientation error in degrees
     * W   = Angular velocity in degrees/second
     * PWM = ESC command in microseconds
     * B   = Magnetic field magnitude in microtesla
     * ======================================================== */

    serialPrintf(
        "%s %s E %.2f W %.2f PWM %d B %.1f\r\n",
        a->name,
        enabled ? "RUN" : "STOP",
        error,
        rate,
        pwm,
        norm3(s.m));
  }

  /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 *
 * HSI = 16 MHz
 * PLLM = 4
 * PLLN = 85
 * PLLR = 2
 *
 * SYSCLK = 170 MHz
 */

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /* Configure the main internal regulator output voltage */

  HAL_PWREx_ControlVoltageScaling(
      PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /* Initialize RCC oscillators */

  RCC_OscInitStruct.OscillatorType =
      RCC_OSCILLATORTYPE_HSI;

  RCC_OscInitStruct.HSIState =
      RCC_HSI_ON;

  RCC_OscInitStruct.HSICalibrationValue =
      RCC_HSICALIBRATION_DEFAULT;

  RCC_OscInitStruct.PLL.PLLState =
      RCC_PLL_ON;

  RCC_OscInitStruct.PLL.PLLSource =
      RCC_PLLSOURCE_HSI;

  RCC_OscInitStruct.PLL.PLLM =
      RCC_PLLM_DIV4;

  RCC_OscInitStruct.PLL.PLLN = 85;

  RCC_OscInitStruct.PLL.PLLP =
      RCC_PLLP_DIV2;

  RCC_OscInitStruct.PLL.PLLQ =
      RCC_PLLQ_DIV2;

  RCC_OscInitStruct.PLL.PLLR =
      RCC_PLLR_DIV2;

  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /* Initialize CPU, AHB and APB bus clocks */

  RCC_ClkInitStruct.ClockType =
      RCC_CLOCKTYPE_HCLK    |
      RCC_CLOCKTYPE_SYSCLK  |
      RCC_CLOCKTYPE_PCLK1   |
      RCC_CLOCKTYPE_PCLK2;

  RCC_ClkInitStruct.SYSCLKSource =
      RCC_SYSCLKSOURCE_PLLCLK;

  RCC_ClkInitStruct.AHBCLKDivider =
      RCC_SYSCLK_DIV1;

  RCC_ClkInitStruct.APB1CLKDivider =
      RCC_HCLK_DIV1;

  RCC_ClkInitStruct.APB2CLKDivider =
      RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct,
                          FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
 * @brief I2C1 Initialization Function
 * @param None
 * @retval None
 *
 * PB8 -> I2C1_SCL
 * PB9 -> I2C1_SDA
 *
 * Standard mode: 100 kHz
 */

static void MX_I2C1_Init(void)
{
  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */

  hi2c1.Instance = I2C1;

  hi2c1.Init.Timing = 0x30A0A7FB;

  hi2c1.Init.OwnAddress1 = 0;

  hi2c1.Init.AddressingMode =
      I2C_ADDRESSINGMODE_7BIT;

  hi2c1.Init.DualAddressMode =
      I2C_DUALADDRESS_DISABLE;

  hi2c1.Init.OwnAddress2 = 0;

  hi2c1.Init.OwnAddress2Masks =
      I2C_OA2_NOMASK;

  hi2c1.Init.GeneralCallMode =
      I2C_GENERALCALL_DISABLE;

  hi2c1.Init.NoStretchMode =
      I2C_NOSTRETCH_DISABLE;

  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /* Configure analog filter */

  if (HAL_I2CEx_ConfigAnalogFilter(
          &hi2c1,
          I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /* Configure digital filter */

  if (HAL_I2CEx_ConfigDigitalFilter(
          &hi2c1,
          0) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */
}

/**
 * @brief LPUART1 Initialization Function
 * @param None
 * @retval None
 *
 * PA2 -> LPUART1_TX
 * PA3 -> LPUART1_RX
 *
 * Baud rate = 115200
 */

static void MX_LPUART1_UART_Init(void)
{
  /* USER CODE BEGIN LPUART1_Init 0 */

  /* USER CODE END LPUART1_Init 0 */

  /* USER CODE BEGIN LPUART1_Init 1 */

  /* USER CODE END LPUART1_Init 1 */

  hlpuart1.Instance = LPUART1;

  hlpuart1.Init.BaudRate = 115200;

  hlpuart1.Init.WordLength =
      UART_WORDLENGTH_8B;

  hlpuart1.Init.StopBits =
      UART_STOPBITS_1;

  hlpuart1.Init.Parity =
      UART_PARITY_NONE;

  hlpuart1.Init.Mode =
      UART_MODE_TX_RX;

  hlpuart1.Init.HwFlowCtl =
      UART_HWCONTROL_NONE;

  hlpuart1.Init.OneBitSampling =
      UART_ONE_BIT_SAMPLE_DISABLE;

  hlpuart1.Init.ClockPrescaler =
      UART_PRESCALER_DIV1;

  hlpuart1.AdvancedInit.AdvFeatureInit =
      UART_ADVFEATURE_NO_INIT;

  if (HAL_UART_Init(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_UARTEx_SetTxFifoThreshold(
          &hlpuart1,
          UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_UARTEx_SetRxFifoThreshold(
          &hlpuart1,
          UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_UARTEx_DisableFifoMode(
          &hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE BEGIN LPUART1_Init 2 */

  /* USER CODE END LPUART1_Init 2 */
}

/**
 * @brief TIM3 Initialization Function
 * @param None
 * @retval None
 *
 * Timer clock = 170 MHz
 * Prescaler   = 169
 * Counter     = 1 MHz
 * Period      = 19999
 * PWM         = 50 Hz
 *
 * TIM3_CH1 -> PA6
 * TIM3_CH2 -> PA7
 * TIM3_CH3 -> PB0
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

  htim3.Init.Prescaler = 169;

  htim3.Init.CounterMode =
      TIM_COUNTERMODE_UP;

  htim3.Init.Period = 19999;

  htim3.Init.ClockDivision =
      TIM_CLOCKDIVISION_DIV1;

  htim3.Init.AutoReloadPreload =
      TIM_AUTORELOAD_PRELOAD_DISABLE;

  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }

  /* Configure timer master synchronization */

  sMasterConfig.MasterOutputTrigger =
      TIM_TRGO_RESET;

  sMasterConfig.MasterSlaveMode =
      TIM_MASTERSLAVEMODE_DISABLE;

  if (HAL_TIMEx_MasterConfigSynchronization(
          &htim3,
          &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /* Configure PWM output */

  sConfigOC.OCMode =
      TIM_OCMODE_PWM1;

  sConfigOC.Pulse =
      PWM_STOP;

  sConfigOC.OCPolarity =
      TIM_OCPOLARITY_HIGH;

  sConfigOC.OCFastMode =
      TIM_OCFAST_DISABLE;

  /* Configure Channel 1 */

  if (HAL_TIM_PWM_ConfigChannel(
          &htim3,
          &sConfigOC,
          TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

  /* Configure Channel 2 */

  if (HAL_TIM_PWM_ConfigChannel(
          &htim3,
          &sConfigOC,
          TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }

  /* Configure Channel 3 */

  if (HAL_TIM_PWM_ConfigChannel(
          &htim3,
          &sConfigOC,
          TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

  HAL_TIM_MspPostInit(&htim3);
}

/**
 * @brief GPIO Initialization Function
 * @param None
 * @retval None
 *
 * PA5 -> LD2 orientation status LED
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
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* Configure GPIO output level */

  HAL_GPIO_WritePin(LD2_GPIO_Port,
                    LD2_Pin,
                    GPIO_PIN_RESET);

  /* Configure LD2 GPIO pin */

  GPIO_InitStruct.Pin =
      LD2_Pin;

  GPIO_InitStruct.Mode =
      GPIO_MODE_OUTPUT_PP;

  GPIO_InitStruct.Pull =
      GPIO_NOPULL;

  GPIO_InitStruct.Speed =
      GPIO_SPEED_FREQ_LOW;

  HAL_GPIO_Init(LD2_GPIO_Port,
                &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* ============================================================
 * SET ALL ESC CHANNELS TO NEUTRAL
 *
 * Neutral pulse width = 1500 us
 * ============================================================ */

static void setAllNeutral(void)
{
  for (int i = 0; i < NUM_AXES; i++)
  {
    __HAL_TIM_SET_COMPARE(
        &htim3,
        ax[i].tim_ch,
        PWM_STOP);
  }
}

/* ============================================================
 * RESET CONTROLLER INTEGRAL TERMS
 * ============================================================ */

static void resetIntegrals(void)
{
  for (int i = 0; i < NUM_AXES; i++)
  {
    ax[i].integral = 0.0f;
  }
}

/* ============================================================
 * UART SERIAL PRINT FUNCTION
 *
 * Supports formatted integer and floating-point values.
 *
 * Enable -u _printf_float in STM32CubeIDE.
 * ============================================================ */

void serialPrintf(const char *fmt, ...)
{
  char buf[160];

  va_list args;

  va_start(args, fmt);

  int len = vsnprintf(buf,
                      sizeof(buf),
                      fmt,
                      args);

  va_end(args);

  if (len > 0)
  {
    if (len >= (int)sizeof(buf))
    {
      len = sizeof(buf) - 1;
    }

    HAL_UART_Transmit(&hlpuart1,
                      (uint8_t *)buf,
                      (uint16_t)len,
                      100);
  }
}

/* USER CODE END 4 */

/**
 * @brief This function is executed in case of error occurrence.
 * @retval None
 */

void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */

  __disable_irq();

  /* Return PWM channels to neutral if TIM3 was initialized */

  if (htim3.Instance == TIM3)
  {
    setAllNeutral();
  }

  while (1)
  {
  }

  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT

/**
 * @brief Reports the name of the source file and source line
 *        number where an assert_param error has occurred.
 * @param file: Pointer to the source file name
 * @param line: Source line number
 * @retval None
 */

void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */

  /* User can add implementation to report file name
   * and line number if required.
   */

  /* USER CODE END 6 */
}

#endif /* USE_FULL_ASSERT */
