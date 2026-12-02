/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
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
#include <stdio.h>
#include <math.h>
#include<stdlib.h>
#include"ssd1306.h"
#include"ssd1306_fonts.h"
#include "ssd1306_tests.h"
#include"string.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
enum { PHASE_ROTATION, PHASE_AVANCE, PHASE_FIN };
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define PI 3.14159265
#define RAYON 33.5 // rayon des roues en mm
#define IMPULSIONS 102 // nombre d'impulsions par tour des encodeurs
#define ENTREAX 255 // entre axe des deux roues
#define PWM_MAX   65535.0
#define CMD_MAX   100.0    // commande en %
#define SUM_MAX   2.0
#define DEADBAND  30.0
#define DT       0.01      // periode de TIM2 (s) : 100 Hz, regle dans main() (voir USER CODE 2)

#define TETA_TOL      0.06 // tolerance d'angle (rad, environ 3.4 degres)
#define DIST_TOL      20.0  // tolerance de distance (mm)
#define SETTLE_COUNT  10    // periodes consecutives dans la tolerance (0.1 s a 100 Hz)

// Trajectoire : O(0,0) -> X(0,1000) -> Y(500,1500) -> Z(0,1500)
#define NB_LEGS       3
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM2_Init(void);
static void MX_I2C2_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */
void displayFloatOnOLED(double value);
void setMotor(uint32_t chFwd, uint32_t chBwd, double cmd);
void stopMotors(void);
void regulation(void);
void updateOled(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
char *txt;
volatile int32_t gCount;


volatile int32_t gTickCountRight;
volatile int32_t gSpeedTickRight;
volatile int32_t gTickCountPrevRight=0;
volatile double  gDistanceRight;
volatile double  gDistancePrevRight;

volatile int32_t gTickCountLeft;
volatile int32_t gSpeedTickLeft;
volatile int32_t gTickCountPrevLeft=0;
volatile double  gDistanceLeft;
volatile double  gDistancePrevLeft;

volatile double gXPrev    = 0;
volatile double gYPrev    = 0;
volatile double gTetaPrev = 0;
volatile double gX        = 0;//To modify if necessary
volatile double gY        = 0;//To modify if necessary
volatile double gTeta     = 0;//To modify if necessary
volatile double gTetaDeg  = 0;

// Tableau des troncons : cap absolu (rad) et longueur (mm) de chaque troncon
const double kAngle[NB_LEGS] = { PI/2, PI/4, PI };
const double kDist [NB_LEGS] = { 1000.0, 707.1, 500.0 };
volatile int gLeg = 0;                                      // troncon en cours

// Cibles du troncon en cours (mises a jour a chaque changement de troncon)
double gTetaTarget        = PI/2;     // cap voulu (rad)
double gDistTarget        = 1000;     // distance voulue (mm)

// Commandes finales (%)
volatile double gCmdLeft  = 0;
volatile double gCmdRight = 0;
double gDistError         = 0;
double gBase              = 0;


double gKpTeta             =50;
double gKdTeta             =0;
double gKiTeta             =100;
double gKpPos              =0.2;
double gSetpointSpeedLeft  =0;
double gSetpointSpeedRight =0;
double gTetaError          =0;
double gTetaPosition       =0;
double gTetaErrorSum       =0;
double gTetaErrorPrev      =0;

volatile int gPhase        = PHASE_ROTATION;
int    gSettle             = 0;
double gDistRef            = 0;
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */


 // char OledText1[]="N7ebbek!!!";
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
  MX_TIM2_Init();
  MX_I2C2_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  ssd1306_Init();
  ssd1306_TestDrawBitmap();

  // Periode de TIM2 : 10 kHz / 100 = 100 Hz (DT = 0.01 s)
  // Reglee ici pour ne pas modifier la configuration generee par CubeMX
  __HAL_TIM_SET_AUTORELOAD(&htim2, 99);
  __HAL_TIM_SET_COUNTER(&htim2, 0);

  // Gains de depart (a regler ensuite)
  // gKpTeta = 50; gKiTeta = 0; gKdTeta = 0; gKpPos = 0.2;

  // Initialisation de la mission : on commence par le troncon 0 (O -> X)
  gLeg = 0;
  gTetaTarget = kAngle[0];
  gDistTarget = kDist[0];
  gDistRef = 0;
  gSettle  = 0;
  gPhase = (fabs(gTetaTarget) > TETA_TOL) ? PHASE_ROTATION : PHASE_AVANCE;

  // Demarrage des 4 voies PWM du pont H (TIM3)
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
  HAL_TIM_Base_Start_IT(&htim2);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
      HAL_Delay(1000);
	  gCount++;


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
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 400000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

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

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 8399;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 999;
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
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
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
  sConfigOC.Pulse = 0;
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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /*Configure GPIO pins : PB1 PB3 */
  GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PB15 PB5 */
  GPIO_InitStruct.Pin = GPIO_PIN_15|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* ---------- Pilotage d'un moteur via le L298N ----------
   cmd en % (-100 .. +100), une voie PWM par sens de rotation */
void setMotor(uint32_t chFwd, uint32_t chBwd, double cmd)
{
  if (cmd >  CMD_MAX) cmd =  CMD_MAX;
  if (cmd < -CMD_MAX) cmd = -CMD_MAX;
  uint32_t pulse = (uint32_t)(fabs(cmd) * PWM_MAX / 100.0);

  if (cmd >= 0) {
    __HAL_TIM_SET_COMPARE(&htim3, chFwd, pulse);
    __HAL_TIM_SET_COMPARE(&htim3, chBwd, 0);
  } else {
    __HAL_TIM_SET_COMPARE(&htim3, chFwd, 0);
    __HAL_TIM_SET_COMPARE(&htim3, chBwd, pulse);
  }
}

/* ---------- Arret des deux moteurs ---------- */
void stopMotors(void)
{
  gCmdLeft = 0;
  gCmdRight = 0;
  setMotor(TIM_CHANNEL_1, TIM_CHANNEL_2, 0);
  setMotor(TIM_CHANNEL_3, TIM_CHANNEL_4, 0);
}

/* ---------- Regulation : suite de troncons (rotation puis avance) ---------- */
void regulation(void)
{
  // distance parcourue depuis le debut du troncon en cours
  double dist = (gDistanceRight + gDistanceLeft) / 2.0 - gDistRef;

  gDistError = gDistTarget - dist;
  gTetaError = gTetaTarget - gTeta;                 // Error = Setpoint - X
	//gTetaPosition = atan2(gY, gX);
	//gTetaError = gTetaTarget - gTetaPosition;
  switch (gPhase)
  {
    /* ----- Rotation sur place vers le cap du troncon ----- */
    case PHASE_ROTATION:
      gBase = 0;
      if (fabs(gTetaError) < TETA_TOL) gSettle++; else gSettle = 0;

      if (gSettle >= SETTLE_COUNT)                  // angle atteint
      {
        gSettle = 0;
        gTetaErrorSum  = 0;
        gTetaErrorPrev = 0;
        gTetaError = 0;
        gDistRef = (gDistanceRight + gDistanceLeft) / 2.0;  // debut de l'avance
        gPhase = PHASE_AVANCE;
      }
      break;

    /* ----- Avance en gardant le cap ----- */
    case PHASE_AVANCE:
      gBase = gKpPos * gDistError;
      if (gBase >  80.0) gBase =  80.0;
      if (gBase < -80.0) gBase = -80.0;
      //if (fabs(gDistError) < DIST_TOL && fabs(gTetaTarget - gTeta) < TETA_TOL)
      if (fabs(gDistError) < DIST_TOL && fabs(gTetaError) < TETA_TOL)   // sommet atteint
      {
        gTetaErrorSum = 0;
        stopMotors();

        if (gSettle < SETTLE_COUNT) gSettle++;      // courte pause au sommet
        if (gSettle >= SETTLE_COUNT && gLeg < NB_LEGS - 1)
        {
          gSettle = 0;
          gLeg++;                                   // troncon suivant
          gTetaTarget = kAngle[gLeg];
          gDistTarget = kDist[gLeg];
          gPhase = PHASE_ROTATION;
        }
        return;                                     // dernier sommet : position tenue, moteurs coupes
      }
      gSettle = 0;
      break;

    /* ----- Securite ----- */
    case PHASE_FIN:
    default:
      gBase = 0;
      stopMotors();
      return;
  }

  /* ----- PID de cap ----- */
  if (gPhase == PHASE_AVANCE) gTetaErrorSum += gTetaError * DT;   // integrale seulement pendant l'avance
  else                        gTetaErrorSum = 0;

  if (gTetaErrorSum >  SUM_MAX) gTetaErrorSum =  SUM_MAX;   // anti-windup
  if (gTetaErrorSum < -SUM_MAX) gTetaErrorSum = -SUM_MAX;

  double corr = gTetaError * gKpTeta
              + ((gTetaError - gTetaErrorPrev) / DT) * gKdTeta
              + gTetaErrorSum * gKiTeta;
  gTetaErrorPrev = gTetaError;

  /* ----- Mixage differentiel ----- */
  gCmdLeft  = gBase - corr;
  gCmdRight = gBase + corr;

  /* ----- Zone morte ----- */
  if (gCmdLeft  > 0 && gCmdLeft  <  DEADBAND) gCmdLeft  =  DEADBAND;
  if (gCmdLeft  < 0 && gCmdLeft  > -DEADBAND) gCmdLeft  = -DEADBAND;
  if (gCmdRight > 0 && gCmdRight <  DEADBAND) gCmdRight =  DEADBAND;
  if (gCmdRight < 0 && gCmdRight > -DEADBAND) gCmdRight = -DEADBAND;

  /* ----- Rotation : dans la tolerance, on arrete les roues ----- */
  if (gPhase == PHASE_ROTATION && fabs(gTetaError) < TETA_TOL)
  {
    gCmdLeft  = 0;
    gCmdRight = 0;
  }

  /* ----- Envoi aux moteurs : gauche CH1/CH2, droite CH3/CH4 ----- */
  setMotor(TIM_CHANNEL_1, TIM_CHANNEL_2, gCmdLeft);
  setMotor(TIM_CHANNEL_3, TIM_CHANNEL_4, gCmdRight);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* Prevent unused argument(s) compilation warning */
  UNUSED(htim);

  /* NOTE : This function should not be modified, when the callback is needed,
            the HAL_TIM_PeriodElapsedCallback could be implemented in the user file
   */
  /////////////////////////////Odometry///////////////////////////
  if((gTickCountRight!=gTickCountPrevRight)||(gTickCountLeft!=gTickCountPrevLeft))
  {
   gSpeedTickRight=gTickCountRight-gTickCountPrevRight;
   gDistancePrevRight = (gTickCountPrevRight * 2 * PI * RAYON) / IMPULSIONS;


   gSpeedTickLeft=gTickCountLeft-gTickCountPrevLeft;
   gDistancePrevLeft = (gTickCountPrevLeft * 2 * PI * RAYON) / IMPULSIONS;


   gDistanceRight=  (gTickCountRight * 2 * PI * RAYON) / IMPULSIONS;
   gDistanceLeft =  (gTickCountLeft  * 2 * PI * RAYON) / IMPULSIONS;
   gTickCountPrevRight=gTickCountRight;
   gTickCountPrevLeft=gTickCountLeft;

   gTeta=gTetaPrev+(gDistanceRight-gDistanceLeft)/ENTREAX;

   gX=gXPrev+(((gDistanceRight-gDistancePrevRight)+(gDistanceLeft-gDistancePrevLeft))*cos(gTeta))/2;
   gXPrev=gX;

   gY=gYPrev+(((gDistanceRight-gDistancePrevRight)+(gDistanceLeft-gDistancePrevLeft))*sin(gTeta))/2;
   gYPrev=gY;

   //gTetaPrev=gTeta;
   gTetaDeg=fmod((gTeta),(2 * PI))*360/(2 * PI);
   //updateOled();
  }
   ////////////////////////////////Regulation///////////////////////////////////
   regulation();


}


void displayFloatOnOLED(double value)
{
    char buffer[15]; // Buffer pour stocker la chaine de caracteres

    // Conversion du float en chaine de caracteres
    snprintf(buffer, sizeof(buffer), "%.0f", value);
    ssd1306_WriteString(buffer,Font_11x18,White);

}
void updateOled(void)
{ ssd1306_Fill(Black);

  ssd1306_SetCursor(0,0);
  ssd1306_WriteString("O:",Font_11x18,White);
  displayFloatOnOLED(gTetaDeg);
  ssd1306_WriteString("o",Font_6x8,White);


  ssd1306_SetCursor(0,20);
  ssd1306_WriteString("Y:",Font_11x18,White);
  displayFloatOnOLED(gY);
  ssd1306_WriteString("mm",Font_11x18,White);

  ssd1306_SetCursor(0,40);
  ssd1306_WriteString("X:",Font_11x18,White);
  displayFloatOnOLED(gX);
  ssd1306_WriteString("mm",Font_11x18,White);

  ssd1306_UpdateScreen();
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

#ifdef  USE_FULL_ASSERT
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
