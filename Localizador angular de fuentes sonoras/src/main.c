/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "arm_math.h"
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "u8g2.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ---- Constantes generales ---- */
#define SOUND_SPEED_NOMINAL_MPS  343.0f   // Usado solo para acotar la ventana de búsqueda (maxLag)
#define TRIANGLE_SIDE_M           0.06f
#define SAMPLE_RATE_HZ        48000.0f

#define FRAMES_PER_HALF            512
#define HALF_WORDS                 (FRAMES_PER_HALF * 2)
#define BUFFER_WORDS                (HALF_WORDS * 2)

#define ANALYSIS_WIN                256
#define FFT_LEN                     ANALYSIS_WIN

#define NOISE_ALPHA                  0.1f
#define TRIGGER_FACTOR                6.0f
#define COOLDOWN_MS                 400

#define FILTER_HPF_FC               300.0f
#define FILTER_LPF_FC              8000.0f
#define FILTER_Q                     0.70710678f
#define NUM_STAGES                   2

#define GCC_EPS                      1e-10f      //Constante muy pequeña epsilon
#define CAL_TAU2_OFFSET_SAMPLES       -0.33375f
#define DEG_OFFSET                    60.0f

/* ---- FreeRTOS: bits de notificación desde las ISRs de I2S ---- */
#define NOTIF_HALF_AB   (1UL << 0)
#define NOTIF_HALF_C    (1UL << 1)
#define NOTIF_FULL_AB   (1UL << 2)
#define NOTIF_FULL_C    (1UL << 3)

/* ---- FreeRTOS: prioridades y tamaños de pila ---- */
#define PRIO_DSP        (tskIDLE_PRIORITY + 3)
#define PRIO_ANGLECALC  (tskIDLE_PRIORITY + 2)
#define PRIO_OUTPUT     (tskIDLE_PRIORITY + 1)
#define PRIO_DISPLAY    (tskIDLE_PRIORITY + 1)

#define STACK_DSP        (configMINIMAL_STACK_SIZE * 4)
#define STACK_ANGLECALC  (configMINIMAL_STACK_SIZE * 4)
#define STACK_OUTPUT     (configMINIMAL_STACK_SIZE * 2)
#define STACK_DISPLAY    (configMINIMAL_STACK_SIZE * 4)   // u8g2 usa algo de stack para dibujar/fuentes

/* ---- Geometría del mapa cartesiano en el display (ST7920 128x64, montado en vertical) ---- */
#define LCD_WIDTH            64    // ancho lógico YA rotado (vertical)
#define LCD_HEIGHT          128    // alto lógico YA rotado
#define MAP_CENTER_X          32   // LCD_WIDTH / 2
#define MAP_CENTER_Y          46   // más espacio abajo para el texto del ángulo
#define MAP_RADIUS             26
#define MAP_POINT_RADIUS         3

#define POOL_SIZE  3   // cuántos "aplausos candidatos" pueden estar trabajandose a la vez

/* ---- LM35 (PB1, ADC1_IN9) y corrección de velocidad del sonido por temperatura ---- */
#define TEMP_TASK_PERIOD_MS       2000   // la temperatura ambiente no cambia rápido, no hace falta más seguido
#define LM35_MV_PER_DEGREE           0.01f   // LM35: 10mV por °C
#define ADC_VREF_VOLTS                3.3f
#define ADC_MAX_COUNTS              4095.0f  // 12 bits
#define PRIO_TEMP        (tskIDLE_PRIORITY + 1)
#define STACK_TEMP       (configMINIMAL_STACK_SIZE * 2)

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------* */

ADC_HandleTypeDef hadc1;

I2S_HandleTypeDef hi2s2;
I2S_HandleTypeDef hi2s3;
DMA_HandleTypeDef hdma_spi2_rx;
DMA_HandleTypeDef hdma_spi3_rx;

SPI_HandleTypeDef hspi1;

UART_HandleTypeDef huart1;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* USER CODE BEGIN PV */

static int16_t i2sBufferAB[BUFFER_WORDS]; //mic0 y mic1
static int16_t i2sBufferC[BUFFER_WORDS];  //mic2


static float32_t noiseFloor = 50.0f;
static uint32_t lastTriggerTick = 0;

char uartMsg[160];

/* ---- Velocidad del sonido corregida por temperatura (actualizada por Task_Temperature) ----
 * volatile porque la escribe una tarea y la lee otra; un float32 se lee/escribe en una sola
 * instrucción en Cortex-M4 (acceso alineado de 32 bits), así que no hace falta mutex acá. */
static volatile float32_t currentSoundSpeedMps = 343.0f;

/* ---- Filtro IIR, uno por canal ---- */
static float32_t filterCoeffs[5 * NUM_STAGES];
static float32_t filterState0[4 * NUM_STAGES];
static float32_t filterState1[4 * NUM_STAGES];
static float32_t filterState2[4 * NUM_STAGES];
static arm_biquad_cascade_df2T_instance_f32 filterInst0;
static arm_biquad_cascade_df2T_instance_f32 filterInst1;
static arm_biquad_cascade_df2T_instance_f32 filterInst2;

static float32_t cur0[FRAMES_PER_HALF];
static float32_t cur1[FRAMES_PER_HALF];
static float32_t cur2[FRAMES_PER_HALF];
static float32_t prevHalf0[FRAMES_PER_HALF];
static float32_t prevHalf1[FRAMES_PER_HALF];
static float32_t prevHalf2[FRAMES_PER_HALF];
static float32_t absBuf[2 * FRAMES_PER_HALF];

static float32_t hannWindow[ANALYSIS_WIN];
static float32_t bufX[2 * FFT_LEN];
static float32_t bufY[2 * FFT_LEN];
extern const arm_cfft_instance_f32 arm_cfft_sR_f32_len256;

/* ---- Pool de ventanas "candidatas" (reemplaza a los analysisN[] globales de antes) ---- */
typedef struct {
    float32_t data0[2 * FRAMES_PER_HALF];
    float32_t data1[2 * FRAMES_PER_HALF];
    float32_t data2[2 * FRAMES_PER_HALF];
    uint32_t  peakIdx;
} CandidateWindow_t;

static CandidateWindow_t candidatePool[POOL_SIZE];
static uint8_t nextPoolSlot = 0;

typedef struct {
    float32_t azimuthDeg;
    float32_t tau1;
    float32_t tau2;
} AngleResult_t;

/* ---- Objetos de FreeRTOS ---- */
static TaskHandle_t   taskDSPHandle;
static TaskHandle_t   taskAngleCalcHandle;
static TaskHandle_t   taskOutputHandle;
static TaskHandle_t   taskDisplayHandle;
static TaskHandle_t   taskTempHandle;
static QueueHandle_t  xQueueCandidates;   // guarda uint8_t: índice dentro de candidatePool
static QueueHandle_t  xQueueResults;      // guarda AngleResult_t (para Task_Output)
static QueueHandle_t  xQueueDisplayResults; // guarda AngleResult_t (para Task_Display)
static SemaphoreHandle_t xSemBufferPool;  // semáforo contador, cuenta = slots libres del pool

/* ---- Handle de u8g2 ---- */
u8g2_t u8g2;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_I2S2_Init(void);
static void MX_I2S3_Init(void);
static void MX_SPI1_Init(void);
static void MX_ADC1_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */
static void DesignBandpassCoeffs(float32_t *coeffs, float hpfFc, float lpfFc, float Q, float fs);
static void ProcessHalfBuffers(const int16_t *halfAB, const int16_t *halfC, uint32_t frames);
static float32_t GetGccValue(const float32_t *gccBuf, int lag);
static float32_t ComputeGccLag(const float32_t *chanA, const float32_t *chanB, uint32_t start, int maxLag);
static void RunClapAngleDetection(const float32_t *m0, const float32_t *m1, const float32_t *m2,
                                   uint32_t totalFrames, uint32_t peakIdx, AngleResult_t *outResult);

static void Task_DSP(void *argument);
static void Task_AngleCalc(void *argument);
static void Task_Output(void *argument);
static void Task_Display(void *argument);
static void DrawAngleMap(float32_t azimuthDeg);
static void Task_Temperature(void *argument);

uint8_t u8x8_gpio_and_delay(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr);
uint8_t u8x8_spi(u8x8_t *u8x8, uint8_t msg, uint8_t arg_int, void *arg_ptr);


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
  MX_USART1_UART_Init();
  MX_I2S2_Init();
  MX_I2S3_Init();
  MX_SPI1_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
  DesignBandpassCoeffs(filterCoeffs, FILTER_HPF_FC, FILTER_LPF_FC, FILTER_Q, SAMPLE_RATE_HZ);
  arm_biquad_cascade_df2T_init_f32(&filterInst0, NUM_STAGES, filterCoeffs, filterState0);
  arm_biquad_cascade_df2T_init_f32(&filterInst1, NUM_STAGES, filterCoeffs, filterState1);
  arm_biquad_cascade_df2T_init_f32(&filterInst2, NUM_STAGES, filterCoeffs, filterState2);


  /* ---- Creación de la ventana de Hann ---- */
/*
 * Una ventana Hann (o ventana de Hanning) es una función matemática utilizada en el
 * procesamiento digital de señales para suavizar los extremos de un fragmento de señal
 * antes de analizarlo con la Transformada Rápida de Fourier (FFT).
 * Su objetivo principal es evitar un fenómeno indeseado llamado fuga espectral (spectral leakage).
 */
  for (uint32_t n = 0; n < ANALYSIS_WIN; n++)
  {
	hannWindow[n] = 0.5f * (1.0f - cosf(2.0f * (float)M_PI * n / (ANALYSIS_WIN - 1)));
  }


  /* ---- Creación de colas ---- */
  xQueueCandidates = xQueueCreate(POOL_SIZE, sizeof(uint8_t));
  xQueueResults    = xQueueCreate(4, sizeof(AngleResult_t));
  xQueueDisplayResults = xQueueCreate(4, sizeof(AngleResult_t));

  /* ---- Creación de semáforos ---- */
  xSemBufferPool   = xSemaphoreCreateCounting(POOL_SIZE, POOL_SIZE);

  /* ---- Creación de tareas ---- */
  xTaskCreate(Task_DSP,        "DSP",       STACK_DSP,       NULL, PRIO_DSP,       &taskDSPHandle);
  xTaskCreate(Task_AngleCalc,  "AngleCalc", STACK_ANGLECALC, NULL, PRIO_ANGLECALC, &taskAngleCalcHandle);
  xTaskCreate(Task_Output,     "Output",    STACK_OUTPUT,    NULL, PRIO_OUTPUT,    &taskOutputHandle);
  xTaskCreate(Task_Display,    "Display",   STACK_DISPLAY,   NULL, PRIO_DISPLAY,   &taskDisplayHandle);
  xTaskCreate(Task_Temperature,"Temp",      STACK_TEMP,      NULL, PRIO_TEMP,      &taskTempHandle);

  // El arranque de HAL_I2S_Receive_DMA para hi2s2 e hi2s3 se movió adentro
  // de Task_DSP para que ocurra DESPUÉS de osKernelStart().
  // Para evitar problemas de sincronziación


  /* ---- Inicialización libreria display ST7920 ---- */
  u8g2_Setup_st7920_s_128x64_f(&u8g2, U8G2_R1, u8x8_spi, u8x8_gpio_and_delay);
  u8g2_InitDisplay(&u8g2);   // send init sequence; display sleeps after this
  u8g2_SetPowerSave(&u8g2, 0); // wake up the display

  u8g2_ClearDisplay(&u8g2);

  vTaskStartScheduler();

  /* USER CODE END 2 */

  /* Init scheduler */
  //osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  //defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  //osKernelStart();

  /* We should never get here as control is now taken by the scheduler */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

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
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_I2S_APB1;
  PeriphClkInitStruct.PLLI2S.PLLI2SN = 50;
  PeriphClkInitStruct.PLLI2S.PLLI2SP = RCC_PLLI2SP_DIV2;
  PeriphClkInitStruct.PLLI2S.PLLI2SM = 8;
  PeriphClkInitStruct.PLLI2S.PLLI2SR = 2;
  PeriphClkInitStruct.PLLI2S.PLLI2SQ = 2;
  PeriphClkInitStruct.PLLI2SDivQ = 1;
  PeriphClkInitStruct.I2sApb1ClockSelection = RCC_I2SAPB1CLKSOURCE_PLLI2S;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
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
  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_9;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2S2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2S2_Init(void)
{

  /* USER CODE BEGIN I2S2_Init 0 */

  /* USER CODE END I2S2_Init 0 */

  /* USER CODE BEGIN I2S2_Init 1 */

  /* USER CODE END I2S2_Init 1 */
  hi2s2.Instance = SPI2;
  hi2s2.Init.Mode = I2S_MODE_MASTER_RX;
  hi2s2.Init.Standard = I2S_STANDARD_PHILIPS;
  hi2s2.Init.DataFormat = I2S_DATAFORMAT_16B_EXTENDED;
  hi2s2.Init.MCLKOutput = I2S_MCLKOUTPUT_DISABLE;
  hi2s2.Init.AudioFreq = I2S_AUDIOFREQ_48K;
  hi2s2.Init.CPOL = I2S_CPOL_LOW;
  hi2s2.Init.ClockSource = I2S_CLOCK_PLL;
  hi2s2.Init.FullDuplexMode = I2S_FULLDUPLEXMODE_DISABLE;
  if (HAL_I2S_Init(&hi2s2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2S2_Init 2 */

  /* USER CODE END I2S2_Init 2 */

}

/**
  * @brief I2S3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2S3_Init(void)
{

  /* USER CODE BEGIN I2S3_Init 0 */

  /* USER CODE END I2S3_Init 0 */

  /* USER CODE BEGIN I2S3_Init 1 */

  /* USER CODE END I2S3_Init 1 */
  hi2s3.Instance = SPI3;
  hi2s3.Init.Mode = I2S_MODE_MASTER_RX;
  hi2s3.Init.Standard = I2S_STANDARD_PHILIPS;
  hi2s3.Init.DataFormat = I2S_DATAFORMAT_16B_EXTENDED;
  hi2s3.Init.MCLKOutput = I2S_MCLKOUTPUT_DISABLE;
  hi2s3.Init.AudioFreq = I2S_AUDIOFREQ_48K;
  hi2s3.Init.CPOL = I2S_CPOL_LOW;
  hi2s3.Init.ClockSource = I2S_CLOCK_PLL;
  hi2s3.Init.FullDuplexMode = I2S_FULLDUPLEXMODE_DISABLE;
  if (HAL_I2S_Init(&hi2s3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2S3_Init 2 */

  /* USER CODE END I2S3_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_128;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
  /* DMA1_Stream3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(RESET_GPIO_Port, RESET_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : RESET_Pin */
  GPIO_InitStruct.Pin = RESET_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(RESET_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : CS_Pin */
  GPIO_InitStruct.Pin = CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(CS_GPIO_Port, &GPIO_InitStruct);

}

/* USER CODE BEGIN 4 */

/* Gestiona las operaciones de bajo nivel requeridas por la librería u8x8,
 * como retardos y control de las señales GPIO utilizadas para la comunicación
 * con el display. De esta forma, u8x8 puede utilizar las funciones HAL del
 * STM32 sin acceder directamente al hardware.
 */

uint8_t u8x8_gpio_and_delay(u8x8_t *u8x8, uint8_t msg,
                             uint8_t arg_int, void *arg_ptr)
{
    switch(msg)
    {
    case U8X8_MSG_DELAY_MILLI:
        HAL_Delay(arg_int);
        break;
    case U8X8_MSG_GPIO_CS:
        HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, arg_int);
        break;
    case U8X8_MSG_GPIO_DC:
        //HAL_GPIO_WritePin(DC_GPIO_Port, DC_Pin, arg_int);
        break;
    case U8X8_MSG_GPIO_RESET:
        HAL_GPIO_WritePin(RESET_GPIO_Port, RESET_Pin, arg_int);
        break;
    }
    return 1;
}

/*Gestiona la transferencia de datos del display mediante el periférico SPI
 * del microcontrolador. Además, controla la señal Chip Select (CS) para
 * delimitar el comienzo y el final de cada transferencia de datos.
 */
uint8_t u8x8_spi(u8x8_t *u8x8, uint8_t msg,
                 uint8_t arg_int, void *arg_ptr)
{
    switch(msg)
    {
    case U8X8_MSG_BYTE_SET_DC:
        //HAL_GPIO_WritePin(DC_GPIO_Port, DC_Pin, arg_int);
        break;
    case U8X8_MSG_BYTE_SEND:
        HAL_SPI_Transmit(&hspi1, (uint8_t *)arg_ptr, arg_int, 1000);
        break;
    case U8X8_MSG_BYTE_START_TRANSFER:
        HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_SET);
        break;
    case U8X8_MSG_BYTE_END_TRANSFER:
        HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_RESET);
        break;
    }
    return 1;
}



/* ---- ISRs: solo notifican a Task_DSP, no procesan nada ---- */
void HAL_I2S_RxHalfCpltCallback(I2S_HandleTypeDef *hi2s)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    uint32_t bit = (hi2s->Instance == SPI2) ? NOTIF_HALF_AB : NOTIF_HALF_C;

    // Notificar a la tarea DSP
    /*Uso taskNotifyFromISR porque la alternativa con variables globales consume ciclos
	 * de CPU con la tarea activa mientras espera el flag, con taskNotifyFromISR bloquea
	 * la tarea y deja de consumir hasta que llegue el flag. Además de esta manera
	 * puedo generar un cambio de contexto inmediato con portYIELD_FROM_ISR
	 */
    xTaskNotifyFromISR(taskDSPHandle, bit, eSetBits, &xHigherPriorityTaskWoken);

    // Cambiar de contexto si la tarea DSP tiene mayor prioridad
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void HAL_I2S_RxCpltCallback(I2S_HandleTypeDef *hi2s)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    uint32_t bit = (hi2s->Instance == SPI2) ? NOTIF_FULL_AB : NOTIF_FULL_C;

    // Notificar a la tarea DSP
    /*Uso taskNotifyFromISR porque la alternativa con variables globales consume ciclos
     * de CPU con la tarea activa mientras espera el flag, con taskNotifyFromISR bloquea
     * la tarea y deja de consumir hasta que llegue el flag. Además de esta manera
     * puedo generar un cambio de contexto inmediato con portYIELD_FROM_ISR
     */
    xTaskNotifyFromISR(taskDSPHandle, bit, eSetBits, &xHigherPriorityTaskWoken);

    // Cambiar de contexto si la tarea DSP tiene mayor prioridad
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/* ---- Task_DSP: espera notificaciones, procesa audio, arma candidatos ---- */
static void Task_DSP(void *argument)
{
    uint32_t pendingBits = 0;

    /* Arranca el DMA acá adentro (no en main, antes de osKernelStart) para
     * garantizar que el scheduler ya esté corriendo cuando empiecen a llegar
     * las interrupciones del I2S. */
    HAL_I2S_Receive_DMA(&hi2s2, (uint16_t*)i2sBufferAB, BUFFER_WORDS);
    HAL_I2S_Receive_DMA(&hi2s3, (uint16_t*)i2sBufferC,  BUFFER_WORDS);

    for (;;)
    {
        uint32_t notif = 0;
        /* Limpia todo el valor de notificación al leer (clear-on-exit = 0xFFFFFFFF);
         * los bits que todavía no formen un par completo se guardan en pendingBits
         * para la próxima vuelta. */
        xTaskNotifyWait(0x00000000UL, 0xFFFFFFFFUL, &notif, portMAX_DELAY);
        pendingBits |= notif;

        if ((pendingBits & (NOTIF_HALF_AB | NOTIF_HALF_C)) == (NOTIF_HALF_AB | NOTIF_HALF_C))
        {
            pendingBits &= ~(NOTIF_HALF_AB | NOTIF_HALF_C);
            ProcessHalfBuffers(&i2sBufferAB[0], &i2sBufferC[0], FRAMES_PER_HALF);
        }
        if ((pendingBits & (NOTIF_FULL_AB | NOTIF_FULL_C)) == (NOTIF_FULL_AB | NOTIF_FULL_C))
        {
            pendingBits &= ~(NOTIF_FULL_AB | NOTIF_FULL_C);
            ProcessHalfBuffers(&i2sBufferAB[HALF_WORDS], &i2sBufferC[HALF_WORDS], FRAMES_PER_HALF);
        }
    }
}

/* ---- Task_AngleCalc: consume candidatos de la cola, corre GCC-PHAT ---- */
static void Task_AngleCalc(void *argument)
{
    uint8_t slotIndex;

    for (;;)
    {
        if (xQueueReceive(xQueueCandidates, &slotIndex, portMAX_DELAY) == pdPASS)
        {
            CandidateWindow_t *w = &candidatePool[slotIndex];
            AngleResult_t result;

            RunClapAngleDetection(w->data0, w->data1, w->data2, 2 * FRAMES_PER_HALF, w->peakIdx, &result);

            /* Devuelvo el slot al pool ANTES de encolar el resultado, para que
             * quede libre lo antes posible para el próximo candidato. */
            xSemaphoreGive(xSemBufferPool);

            xQueueSend(xQueueResults, &result, 0);
            xQueueSend(xQueueDisplayResults, &result, 0);
        }
    }
}

/* ---- Task_Output: única tarea que toca el UART ---- */
static void Task_Output(void *argument)
{
    AngleResult_t result;

    for (;;)
    {
        if (xQueueReceive(xQueueResults, &result, portMAX_DELAY) == pdPASS)
        {
            int len = snprintf(uartMsg, sizeof(uartMsg),
                "Aplauso | tau1=%.2f tau2=%.2f muestras | azimut=%.1f deg\r\n",
                result.tau1, result.tau2, result.azimuthDeg);
            HAL_UART_Transmit(&huart1, (uint8_t*)uartMsg, len, 100);
        }
    }
}

/* ---- Task_Display: dibuja el mapa cartesiano del ángulo en el ST7920 ---- */
static void Task_Display(void *argument)
{
    AngleResult_t result;

    u8g2_SetFont(&u8g2, u8g2_font_6x10_tf);   // fuente chica

    /* Pantalla inicial en blanco con el círculo de referencia, antes del primer aplauso */
    DrawAngleMap(0.0f);

    for (;;)
    {

        if (xQueueReceive(xQueueDisplayResults, &result, portMAX_DELAY) == pdPASS)
        {
            DrawAngleMap(result.azimuthDeg);
        }
    }
}

/* ---- Task_Temperature: lee el LM35 (PB1/ADC1_IN9) y corrige la velocidad del sonido ---- */
static void Task_Temperature(void *argument)
{
    for (;;)
    {
        HAL_ADC_Start(&hadc1);
        if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK)
        {
            uint32_t raw = HAL_ADC_GetValue(&hadc1);
            float32_t voltage = ((float32_t)raw * ADC_VREF_VOLTS) / ADC_MAX_COUNTS;
            float32_t tempC = voltage / LM35_MV_PER_DEGREE;

            /* Fórmula estándar (aire seco): c(T) = 331.3 + 0.606*T, T en °C */
            currentSoundSpeedMps = 331.3f + 0.606f * tempC;
        }
        HAL_ADC_Stop(&hadc1);

        vTaskDelay(pdMS_TO_TICKS(TEMP_TASK_PERIOD_MS));
    }
}

/* Dibuja un círculo de referencia (el "mapa" de 360°), un punto marcando de
 * dónde vino el aplauso, una línea tipo aguja desde el centro, y el valor
 * numérico del ángulo debajo.
 *
 * Convención: 0° = derecha, el ángulo crece en sentido anti-horario. */
static void DrawAngleMap(float32_t azimuthDeg)
{
    float32_t rad = azimuthDeg * (float32_t)M_PI / 180.0f;

    // 0° a la derecha:
    // px usa cosf (derecha es positivo)
    // py usa -sinf (arriba es negativo en coordenadas de pantalla)
    int16_t px = MAP_CENTER_X + (int16_t)(MAP_RADIUS * cosf(rad));
    int16_t py = MAP_CENTER_Y - (int16_t)(MAP_RADIUS * sinf(rad));

    u8g2_ClearBuffer(&u8g2);

    /* Círculo de referencia + centro */
    u8g2_DrawCircle(&u8g2, MAP_CENTER_X, MAP_CENTER_Y, MAP_RADIUS, U8G2_DRAW_ALL);
    u8g2_DrawDisc(&u8g2, MAP_CENTER_X, MAP_CENTER_Y, 1, U8G2_DRAW_ALL);

    /* Marca de referencia en 0° (ahora a la DERECHA) */
    u8g2_DrawPixel(&u8g2, MAP_CENTER_X + MAP_RADIUS + 3, MAP_CENTER_Y);

    /* "Aguja" desde el centro hasta el punto, y el punto marcando el ángulo */
    u8g2_DrawLine(&u8g2, MAP_CENTER_X, MAP_CENTER_Y, px, py);
    u8g2_DrawDisc(&u8g2, px, py, MAP_POINT_RADIUS, U8G2_DRAW_ALL);

    /* Valor numérico del ángulo, debajo del círculo */
    char angleStr[16];
    snprintf(angleStr, sizeof(angleStr), "%.1f deg", (double)azimuthDeg);
    u8g2_DrawStr(&u8g2, 2, LCD_HEIGHT - 4, angleStr);

    u8g2_SendBuffer(&u8g2);
}

/* Diseña los coeficientes necesarios para el filtro IIR de dos etapas
 * Pasa-bajos y pasa-altos. */

static void DesignBandpassCoeffs(float32_t *coeffs, float hpfFc, float lpfFc, float Q, float fs)
{
	//Las llaves son bloques de alcance (Scopes locales), para reutilizar los nombres de las variables
    {
        float w0 = 2.0f * (float)M_PI * hpfFc / fs;
        float cosw0 = cosf(w0), sinw0 = sinf(w0);
        float alpha = sinw0 / (2.0f * Q);
        float a0 = 1.0f + alpha;

        float b0 = ((1.0f + cosw0) / 2.0f) / a0;
        float b1 = (-(1.0f + cosw0)) / a0;
        float b2 = ((1.0f + cosw0) / 2.0f) / a0;
        float a1 = (-2.0f * cosw0) / a0;
        float a2 = (1.0f - alpha) / a0;

        coeffs[0] = b0; coeffs[1] = b1; coeffs[2] = b2;
        coeffs[3] = -a1; coeffs[4] = -a2;
    }
    {
        float w0 = 2.0f * (float)M_PI * lpfFc / fs;
        float cosw0 = cosf(w0), sinw0 = sinf(w0);
        float alpha = sinw0 / (2.0f * Q);
        float a0 = 1.0f + alpha;

        float b0 = ((1.0f - cosw0) / 2.0f) / a0;
        float b1 = (1.0f - cosw0) / a0;
        float b2 = ((1.0f - cosw0) / 2.0f) / a0;
        float a1 = (-2.0f * cosw0) / a0;
        float a2 = (1.0f - alpha) / a0;

        coeffs[5] = b0; coeffs[6] = b1; coeffs[7] = b2;
        coeffs[8] = -a1; coeffs[9] = -a2;
    }
}


/* Procesa la mitad de los buffers de los microfonos (separación de canales,
 * transformación a float y filtrado) y además calcula la posición del arreglo
 * en la cual se produce un sonido con energía considerable. Esta
 * información la envía a través de la cola xQueueCandidates para su posterior
 * uso en la tarea Task_AngleCalc
 */
static void ProcessHalfBuffers(const int16_t *halfAB, const int16_t *halfC, uint32_t frames)
{
    static int16_t raw0[FRAMES_PER_HALF];
    static int16_t raw1[FRAMES_PER_HALF];
    static int16_t raw2[FRAMES_PER_HALF];

    for (uint32_t i = 0; i < frames; i++)
    {
        raw0[i] = halfAB[2 * i];
        raw1[i] = halfAB[2 * i + 1];
        raw2[i] = halfC[2 * i];
    }

    arm_q15_to_float((q15_t*)raw0, cur0, frames);
    arm_q15_to_float((q15_t*)raw1, cur1, frames);
    arm_q15_to_float((q15_t*)raw2, cur2, frames);

    /*
     * En el procesamiento digital de señales, la forma
     * Directa II Transpuesta (DF-II-t) es una estructura para implementar
     * filtros IIR (Respuesta Impulsa Finita) que destaca por su eficiencia en
     * memoria y su excelente comportamiento frente a errores numéricos.
     */

    arm_biquad_cascade_df2T_f32(&filterInst0, cur0, cur0, frames);
    arm_biquad_cascade_df2T_f32(&filterInst1, cur1, cur1, frames);
    arm_biquad_cascade_df2T_f32(&filterInst2, cur2, cur2, frames);

    float32_t e0, e1, e2;
    arm_power_f32(cur0, frames, &e0);
    arm_power_f32(cur1, frames, &e1);
    arm_power_f32(cur2, frames, &e2);
    float32_t energy = (e0 + e1 + e2) / (3.0f * frames);

    uint32_t now = HAL_GetTick();
    bool cooldownOk = (now - lastTriggerTick) > COOLDOWN_MS;

    if (energy > noiseFloor * TRIGGER_FACTOR && cooldownOk)
    {
        /* Intenta tomar un slot libre del pool SIN bloquear (timeout = 0):
         * si no hay lugar (ya hay POOL_SIZE candidatos procesandose), se descarta
         * este evento en silencio en vez de acumular trabajo sin límite. */
        if (xSemaphoreTake(xSemBufferPool, 0) == pdTRUE)
        {
            uint8_t slot = nextPoolSlot;
            nextPoolSlot = (nextPoolSlot + 1) % POOL_SIZE;

            CandidateWindow_t *w = &candidatePool[slot];
            memcpy(&w->data0[0], prevHalf0, FRAMES_PER_HALF * sizeof(float32_t));
            memcpy(&w->data1[0], prevHalf1, FRAMES_PER_HALF * sizeof(float32_t));
            memcpy(&w->data2[0], prevHalf2, FRAMES_PER_HALF * sizeof(float32_t));
            memcpy(&w->data0[FRAMES_PER_HALF], cur0, FRAMES_PER_HALF * sizeof(float32_t));
            memcpy(&w->data1[FRAMES_PER_HALF], cur1, FRAMES_PER_HALF * sizeof(float32_t));
            memcpy(&w->data2[FRAMES_PER_HALF], cur2, FRAMES_PER_HALF * sizeof(float32_t));

            /*Se busca el pico (aplauso) solo dentro de data0, porque deberia ser alrededor
             * del mismo índice en los 3 micrófonos (data1,data2). La pequeña diferencia de
             * 10 muestras aprox no genera ningún problema al centrar la ventana de análisis,
             * que es para lo que se usa el peakIdx.
             */
            float32_t peakVal;
            arm_abs_f32(w->data0, absBuf, 2 * FRAMES_PER_HALF);
            arm_max_f32(absBuf, 2 * FRAMES_PER_HALF, &peakVal, &w->peakIdx);

            /*Se transmite solo slot por la cola candidates, porque Task_AngleCalc
             * sabe que lo tiene que buscar en candidatePool[slot]
             */
            xQueueSend(xQueueCandidates, &slot, 0);
            lastTriggerTick = now;
        }
    }
    else
    {
        noiseFloor = (1.0f - NOISE_ALPHA) * noiseFloor + NOISE_ALPHA * energy;
        if (noiseFloor < 1e-6f) noiseFloor = 1e-6f;
    }

    memcpy(prevHalf0, cur0, FRAMES_PER_HALF * sizeof(float32_t));
    memcpy(prevHalf1, cur1, FRAMES_PER_HALF * sizeof(float32_t));
    memcpy(prevHalf2, cur2, FRAMES_PER_HALF * sizeof(float32_t));
}

/*Resuelve el almacenamiento circular de la IFFT.
	 * Si el retardo lag es negativo, se mapea a la parte alta del buffer
	 * correspondiente a las frecuencias/retardos negativos producidos por
	 * la simetría. Lee solo la parte real.
	 */
static float32_t GetGccValue(const float32_t *gccBuf, int lag)
{
    int idx = lag;
    if (idx < 0) idx += FFT_LEN;
    return gccBuf[2 * idx];
}

/*Calcula el retardo entre 2 micrófonos con el procedimiento GCC PATH*/

static float32_t ComputeGccLag(const float32_t *chanA, const float32_t *chanB, uint32_t start, int maxLag)
{
	/*Intercalo en formato complejo [Re0, Im0, Re1, Im1, ...]
	 * porque la funcion arm_cfft_f32 requiere numeros complejos
	 * como entrada.
	 */
    for (uint32_t i = 0; i < ANALYSIS_WIN; i++)
    {
        bufX[2 * i]     = chanA[start + i] * hannWindow[i]; //Parte real
        bufX[2 * i + 1] = 0.0f; //Parte imaginaria
        bufY[2 * i]     = chanB[start + i] * hannWindow[i]; //Parte real
        bufY[2 * i + 1] = 0.0f; //Parte imaginaria
    }

    /*Convierto el canal A y el canal B al dominio de la frecuencia
     * Xi(f) y Xj(f).
     */
    arm_cfft_f32(&arm_cfft_sR_f32_len256, bufX, 0, 1);
    arm_cfft_f32(&arm_cfft_sR_f32_len256, bufY, 0, 1);

    for (uint32_t k = 0; k < FFT_LEN; k++)
    {
        float32_t Are = bufX[2 * k],     Aim = bufX[2 * k + 1];
        float32_t Bre = bufY[2 * k],     Bim = bufY[2 * k + 1];

        /*Calculo de espectro cruzado Gij(f) = Xi(f)*Xj'(f)*/

        float32_t crossRe = Are * Bre + Aim * Bim;
        float32_t crossIm = Aim * Bre - Are * Bim;

        //Normalización PATH
        /*Divide la parte real e imaginaria entre su magnitud |Gij(f)|.
         * GCC_EPS es un numero muy pequeño que proviene de una división por cero
         * si la señal no tiene energía. Con esto se elimina la amplitud y se
         * conserva unicamente la información de fase.
         */

        float32_t mag = sqrtf(crossRe * crossRe + crossIm * crossIm) + GCC_EPS;

        bufX[2 * k]     = crossRe / mag;
        bufX[2 * k + 1] = crossIm / mag;
    }

    // Transformada inversa IFFT y mapeo circular
    /* Regresa al dominio del tiempo para obtener la funcion de correlación Rij(t)*/
    arm_cfft_f32(&arm_cfft_sR_f32_len256, bufX, 1, 1);

    //Busqueda del pico tau = argmaxR(t)
    int bestLag = -maxLag;
    float32_t bestVal = GetGccValue(bufX, -maxLag);
    for (int lag = -maxLag; lag <= maxLag; lag++)
    {
        float32_t v = GetGccValue(bufX, lag);
        if (v > bestVal) { bestVal = v; bestLag = lag; }
    }

    //Refinamiento sub-muestra (Interpolación parabólica)
    /*Permite aumentar la resolucion angular sin tener que
     * aumentar la frecuencia de muestreo y es de bajo costo
     * computacional.
     */

    float32_t cm1 = GetGccValue(bufX, bestLag - 1);
    float32_t c0  = GetGccValue(bufX, bestLag);
    float32_t cp1 = GetGccValue(bufX, bestLag + 1);

    float32_t denom = (cm1 - 2.0f * c0 + cp1);
    float32_t delta = 0.0f;
    if (fabsf(denom) > 1e-9f)
    {
        delta = 0.5f * (cm1 - cp1) / denom;
        if (delta > 1.0f) delta = 1.0f;
        if (delta < -1.0f) delta = -1.0f;
    }

    return (float32_t)bestLag + delta;
}


/*Calcula el ángulo resultante en función de los retardos obtenidos */

static void RunClapAngleDetection(const float32_t *m0, const float32_t *m1, const float32_t *m2,
                                   uint32_t totalFrames, uint32_t peakIdx, AngleResult_t *outResult)
{
	//Ventaneado dinámico de la señal de audio
	/*
	 *Calcula la ventana máxima de búsqueda en muestras según la separación física
	 *de los microfonos (S/c * Fs)
	 */
    int maxLag = (int)ceilf((TRIANGLE_SIDE_M / SOUND_SPEED_NOMINAL_MPS) * SAMPLE_RATE_HZ) + 1;

    /*
     * Centra la ventana alrededor de peakIdx
     */
    uint32_t half = ANALYSIS_WIN / 2;
    uint32_t start = (peakIdx > half) ? (peakIdx - half) : 0;
    if (start + ANALYSIS_WIN >= totalFrames)
    {
        start = totalFrames - ANALYSIS_WIN - 1;
    }

    //Estimación TDOA y calibración
    /*Retardo entre mic 0 y mic 1*/
    float32_t tau1_samples = ComputeGccLag(m0, m1, start, maxLag);

    /*Retardo entre mic 0 y mic 2*/
    float32_t tau2_samples = ComputeGccLag(m0, m2, start, maxLag) - CAL_TAU2_OFFSET_SAMPLES;

    /*Convierto los retardos a segundos diviendo por la frecuencia de muestreo*/
    float32_t tau1_s = tau1_samples / SAMPLE_RATE_HZ;
    float32_t tau2_s = tau2_samples / SAMPLE_RATE_HZ;


    //Saturación física (uso de la temperatura)
    /* Se usa la velocidad corregida por temperatura (currentSoundSpeedMps),
	 * que Task_Temperature va actualizando en segundo plano cada 2 segundos. */
	float32_t c = currentSoundSpeedMps;

    const float32_t SQRT3 = 1.7320508f;

    // 1. Calcular el retardo máximo físico permitido para la temperatura actual
    float32_t tau_max_s = TRIANGLE_SIDE_M / c;

    // 2. Normalizar/Saturar los retardos medidos dentro del límite físico real
    float32_t tau1_clamped = fmaxf(-tau_max_s, fminf(tau1_s, tau_max_s));
    float32_t tau2_clamped = fmaxf(-tau_max_s, fminf(tau2_s, tau_max_s));

    // 3. Convertir a diferencias de distancia física (en metros)
    float32_t d1_m = tau1_clamped * c;
    float32_t d2_m = tau2_clamped * c;

    // 4. Calcular el ángulo sobre la geometría real (donde c impuso la frontera física)
    float32_t ux = d1_m - d2_m;
    float32_t uy = (d1_m + d2_m) / SQRT3;

    //Cálculo del ángulo
    /*Se usa atan2 porque evita la división por cero (no provoca un error matemático)
     * y también determina el cuadrante en función de los signos de x o y,
     * cubriendo los 360° completos.
     */
    float32_t azimuthDeg = atan2f(uy, ux) * (180.0f / (float)M_PI) -DEG_OFFSET;

    if (azimuthDeg < 0.0f) azimuthDeg += 360.0f;

    outResult->azimuthDeg = azimuthDeg;
    outResult->tau1 = tau1_samples;
    outResult->tau2 = tau2_samples;
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END 5 */
}

 /**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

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

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
