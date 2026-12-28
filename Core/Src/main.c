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
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bldc_driver.h"
#include "bldc_6step.h"
#include "encoder.h"
#include "motor_speed.h"
#include "pi_controller.h"
#include "calibration_flash.h"
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MOTOR_DUTY          180U
#define ALIGN_TIME_MS       1000U
#define CALIB_STEP_TIME_MS  300U
#define MOTOR_RUN_TIME_MS   20000U
#define DUTY_TO_CCR         ((float)BLDC_PWM_PERIOD / 100.0f)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
volatile uint8_t forceCalibration = 0U;
/* Encoder */
volatile float mechanicalAngle = 0.0f;
volatile float electricalAngle = 0.0f;

volatile uint8_t magnetStatus = 0;
volatile uint8_t encoderError = 0;

/* Calibration */
volatile float alignAngle = 0.0f;
volatile float nextAngle = 0.0f;
volatile float angleDiff = 0.0f;

volatile int8_t encoderDirection = 0;
volatile uint8_t calibrationOK = 0;

/* Commutation */
volatile uint8_t sector = 0;

/* Motor Control */
volatile uint32_t motorStartTick = 0;
volatile uint8_t motorFinished = 0;
volatile uint8_t motorRunning = 0;

/* Debug */
volatile uint8_t debugState = 0;

volatile float targetRPM = 0.0f;
volatile float speedError = 0.0f;
volatile float motorDuty = 0.0f;

volatile uint16_t motorDutyCCR = 0U;

volatile float piOutput = 0.0f;
volatile int8_t torqueDirection = 1;

static PI_Controller_t speedPI =
{
    .kp = 0.05f,    /* Updated by GetSpeedKp() */
    .ki = 0.35f,

    .integral = 0.0f,

    .outputMin = -5.0f,
    .outputMax = 5.0f
};

volatile uint8_t calibrationSource = 0U;

volatile HAL_StatusTypeDef calibrationLoadStatus = HAL_ERROR;
volatile HAL_StatusTypeDef calibrationSaveStatus = HAL_ERROR;

/* Position Control */
volatile float targetPosition = 90.0f;
volatile float positionError = 0.0f;
volatile float positionKp = 8.0f;
volatile float positionMaxRPM = 80.0f;

/* Acceleration / Deceleration */
volatile float positionAccel = 180.0f;  // RPM/s
volatile float positionDecel = 120.0f;  // RPM/s

/* Profile Debug */
volatile float positionRawRPM = 0.0f;
volatile float positionBrakeRPM = 0.0f;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void Motor_Calibrate(void);
static void Motor_Stop(void);
static void Motor_Control(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static float GetSpeedKp(float targetRPM)
{
    if (targetRPM < 0.0f)
        targetRPM = -targetRPM;

    if (targetRPM <= 60.0f)
        return 0.05f;

    if (targetRPM >= 80.0f)
        return 0.10f;

    return 0.05f + (targetRPM - 60.0f) * 0.0025f;
}

static float Position_Update(float target,
                             float current,
                             float previousRPM,
                             float dt)
{
    float error = target - current;

    /* 1. Shortest path */
    while (error > 180.0f)
        error -= 360.0f;

    while (error < -180.0f)
        error += 360.0f;

    positionError = error;

    /* 2. Position P control */
    positionRawRPM =
        positionKp * error * encoderDirection;

    float output = positionRawRPM;

    /* 3. Maximum speed limit */
    if (output > positionMaxRPM)
        output = positionMaxRPM;
    else if (output < -positionMaxRPM)
        output = -positionMaxRPM;

    /* 4. Braking speed limit */
    positionBrakeRPM = sqrtf(
        positionDecel * fabsf(error) / 3.0f
    );

    if (output > positionBrakeRPM)
        output = positionBrakeRPM;
    else if (output < -positionBrakeRPM)
        output = -positionBrakeRPM;

    /* 5. Prevent immediate command reversal */
    if (output * previousRPM < 0.0f)
        return 0.0f;

    /* 6. Acceleration limit */
    float maxDeltaRPM = positionAccel * dt;

    float previousMagnitude = fabsf(previousRPM);
    float outputMagnitude = fabsf(output);

    if (outputMagnitude >
        previousMagnitude + maxDeltaRPM)
    {
        outputMagnitude =
            previousMagnitude + maxDeltaRPM;

        output = (output >= 0.0f)
                 ? outputMagnitude
                 : -outputMagnitude;
    }

    return output;
}

/* Finds the align angle and encoder direction, then saves them to Flash */
static void Motor_Calibrate(void)
{
    float angle0;
    float angle1;

    uint8_t status = 0U;
    uint8_t sequenceOK = 1U;

    /* Check magnet status */
    HAL_StatusTypeDef result = Encoder_ReadStatus(&status);

    magnetStatus = status;

    if (result == HAL_OK && ENCODER_MAGNET_OK(status))
    {
        /* Step 0 Alignment */
        BLDC_6Step_Apply(0, MOTOR_DUTY);

        HAL_Delay(1);

        BLDC_Driver_Enable();

        HAL_Delay(ALIGN_TIME_MS);

        /* Read alignment angle */
        if (Encoder_ReadAngle(&angle0) == HAL_OK)
        {
            alignAngle = angle0;

            /* One electrical revolution */
            for (uint8_t i = 1; i <= 6; i++)
            {
                BLDC_6Step_Apply(i % 6, MOTOR_DUTY);

                HAL_Delay(CALIB_STEP_TIME_MS);

                if (Encoder_ReadStatus(&status) != HAL_OK ||
                    !ENCODER_MAGNET_OK(status))
                {
                    sequenceOK = 0U;
                    break;
                }
            }

            /* Read final angle */
            if (sequenceOK &&
                Encoder_ReadAngle(&angle1) == HAL_OK)
            {
                nextAngle = angle1;

                angleDiff = nextAngle - alignAngle;

                /* Angle Wrap */
                if (angleDiff > 180.0f)
                {
                    angleDiff -= 360.0f;
                }
                else if (angleDiff < -180.0f)
                {
                    angleDiff += 360.0f;
                }

                /* Check encoder direction */
                if (angleDiff > 45.0f &&
                    angleDiff < 58.0f)
                {
                    encoderDirection = 1;
                    calibrationOK = 1;
                }
                else if (angleDiff < -45.0f &&
                         angleDiff > -58.0f)
                {
                    encoderDirection = -1;
                    calibrationOK = 1;
                }
            }
        }
    }

    /* Disable motor before Flash operation */
    BLDC_Driver_Disable();
    BLDC_Driver_SetPWM(0, 0, 0);

    /* Save only valid calibration data */
    if (calibrationOK == 1U)
    {
        calibrationSaveStatus = CalibrationFlash_Save(
            alignAngle,
            encoderDirection
        );

        if (calibrationSaveStatus == HAL_OK)
        {
            calibrationSource = 2U;
        }
        else
        {
            /* Prevent motor operation on save failure */
            calibrationOK = 0U;
        }
    }
}

static void Motor_Stop(void)
{
    BLDC_Driver_Disable();
    BLDC_Driver_SetPWM(0, 0, 0);
    PI_Reset(&speedPI);

    motorDuty = 0.0f;
    motorDutyCCR = 0U;

    motorRunning = 0;
    motorFinished = 1;
}

/* Position -> speed -> duty, runs once per main loop */
static void Motor_Control(void)
{
    electricalAngle = BLDC_6Step_GetElectricalAngle(
        mechanicalAngle,
        alignAngle,
        encoderDirection
    );

    uint8_t speedUpdated = MotorSpeed_Update(
        mechanicalAngle,
        encoderDirection,
        HAL_GetTick()
    );

    if (motorFinished != 0)
        return;

    /* First motor start */
    if (motorRunning == 0)
    {
        BLDC_6Step_Apply(sector, 0U);
        HAL_Delay(1);
        BLDC_Driver_Enable();

        motorStartTick = HAL_GetTick();
        motorRunning = 1;
    }

    /* Run time limit */
    if (HAL_GetTick() - motorStartTick >= MOTOR_RUN_TIME_MS)
    {
        Motor_Stop();
        debugState = 5;
        return;
    }

    debugState = 3;

    if (speedUpdated == 1U)
    {
        /* Actual control period */
        float dt = (float)speedPeriodMs * 0.001f;

        /* Position control with motion profile */
        targetRPM = Position_Update(
            targetPosition,
            mechanicalAngle,
            targetRPM,
            dt
        );

        /* Speed PI control */
        speedError = targetRPM - filteredRPM;
        speedPI.kp = GetSpeedKp(targetRPM);
        piOutput = PI_Update(&speedPI, speedError, dt);

        /* Separate torque direction and duty magnitude */
        if (piOutput >= 0.0f)
        {
            torqueDirection = 1;
            motorDuty = piOutput;
        }
        else
        {
            torqueDirection = -1;
            motorDuty = -piOutput;
        }

        motorDutyCCR = (uint16_t)(motorDuty * DUTY_TO_CCR);
    }

    /* Commutation */
    sector = BLDC_6Step_GetSector(electricalAngle, torqueDirection);
    BLDC_6Step_Apply(sector, motorDutyCCR);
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
  MX_TIM4_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  BLDC_Driver_Init();

  HAL_Delay(3000);

  if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_RESET)
  {
      HAL_Delay(20);

      if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_RESET)
      {
          forceCalibration = 1U;
      }
  }

  /* Initialize calibration state */
  calibrationOK = 0;
  encoderDirection = 0;
  calibrationSource = 0U;

  float savedAngle = 0.0f;
  int8_t savedDirection = 0;

  /* Load calibration data from Flash */
  calibrationLoadStatus = CalibrationFlash_Load(
      &savedAngle,
      &savedDirection
  );

  if (calibrationLoadStatus == HAL_OK && forceCalibration == 0U)
  {
      /* Restore calibration data */
      alignAngle = savedAngle;
      encoderDirection = savedDirection;

      calibrationOK = 1;
      calibrationSource = 1U;
  }
  else
  {
      Motor_Calibrate();
  }

  /* Ensure motor is disabled */
  BLDC_Driver_Disable();
  BLDC_Driver_SetPWM(0, 0, 0);

  /* Initialize motor control */
  motorRunning = 0;
  motorFinished = 0;
  motorStartTick = 0;

  MotorSpeed_Reset();
  PI_Reset(&speedPI);

  motorDuty = 0.0f;
  motorDutyCCR = 0U;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    float angle;
    uint8_t status;

    if (Encoder_ReadAngle(&angle) == HAL_OK &&
        Encoder_ReadStatus(&status) == HAL_OK)
    {
      mechanicalAngle = angle;
      magnetStatus = status;
      encoderError = 0;

      if (calibrationOK != 1)
      {
        /* Calibration failure */
        debugState = 1;
        Motor_Stop();
      }
      else if (!ENCODER_MAGNET_OK(status))
      {
        /* Magnet error */
        debugState = 2;
        Motor_Stop();
      }
      else
      {
        Motor_Control();
      }
    }
    else
    {
      /* I2C communication error */
      encoderError = 1;
      debugState = 4;
      Motor_Stop();
    }

    HAL_Delay(1);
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
