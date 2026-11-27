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
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/

/* USER CODE BEGIN Includes */
#include "usbd_cdc_if.h"
#include <string.h>
#include <stdio.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/

/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/

/* USER CODE BEGIN PD */
#define ADC_CANALES 2
#define ADC_MUESTRAS 1024
#define ADC_BUFFER_SIZE (ADC_CANALES * ADC_MUESTRAS)

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;
I2C_HandleTypeDef hi2c1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */
uint32_t tiempoLED = 0;

extern volatile uint8_t comandoListo;
extern volatile uint8_t comandoUSB;
static uint8_t respuesta[] = "STM32 conectado\r\n";

static uint8_t led1On[] = "LED_1 ON\r\n";
static uint8_t led1Off[] = "LED_1 OFF\r\n";
static uint8_t led2On[] = "LED_2 ON\r\n";
static uint8_t led2Off[] = "LED_2 OFF\r\n";

static uint8_t ambosOn[] = "GPIO 11\r\n";
static uint8_t ambosOff[] = "GPIO 00\r\n";
static uint8_t primeroOn[] = "GPIO 10\r\n";
static uint8_t segundoOn[] = "GPIO 01\r\n";

static uint8_t comandoEjecutado = 0;
static uint8_t direccionI2C = 0x20;
static uint8_t estadoPCF[16] = {
    0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF
};

static uint8_t respuestaI2C[128];
static uint16_t longitudI2C = 0;

static uint32_t frecuenciaPWM = 1000;
static uint8_t dutyPWM1 = 0;
static uint8_t dutyPWM2 = 0;
static uint8_t respuestaPWM[80];
static uint16_t longitudPWM = 0;

static volatile uint16_t adcBuffer[2 * ADC_BUFFER_SIZE];
static volatile uint8_t adcSolicitud = 0;
static uint16_t adcTx[ADC_BUFFER_SIZE];
static volatile uint8_t adcCompletoListo = 0;
static volatile uint8_t adcDescartar = 0;
static uint32_t frecuenciaADC = 10000;
static const uint32_t frecuenciasADC[] = {1000, 2000, 5000, 10000, 20000};
static uint8_t respuestaADC[40];
static uint16_t longitudADC;
static uint8_t errorComando[] = "ERR COMANDO INVALIDO\r\n";

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);

/* USER CODE BEGIN PFP */
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/

/* USER CODE BEGIN 0 */
uint8_t indicePCF(void)
{
    if (direccionI2C >= 0x38)
        return direccionI2C - 0x38 + 8;
    return direccionI2C - 0x20;
}

void escanearI2C(void)
{
    uint16_t posicion = 0;
    posicion += sprintf(
        (char *)respuestaI2C, "I2C SCAN");

    for (uint8_t direccion = 0x08;
         direccion <= 0x77;
         direccion++)
    {
        if (HAL_I2C_IsDeviceReady(
            &hi2c1, direccion << 1, 1, 5) == HAL_OK)
        {
            if (posicion + 8 >= sizeof(respuestaI2C))
                break;
            posicion += sprintf(
                (char *)&respuestaI2C[posicion],
                " %02X", direccion);
        }
    }

    posicion += sprintf(
        (char *)&respuestaI2C[posicion], "\r\n");
    longitudI2C = posicion;
}

void leerPCF(void)
{
    uint8_t dato = 0xFF;
    HAL_StatusTypeDef resultado;
    resultado = HAL_I2C_Master_Receive(
        &hi2c1,
        (uint16_t)(direccionI2C << 1),
        &dato,
        1,
        100
    );

    if (resultado == HAL_OK)
    {
        longitudI2C = sprintf(
            (char *)respuestaI2C,
            "PCF %02X %02X %02X\r\n",
            direccionI2C,
            estadoPCF[indicePCF()],
            dato
        );
    }
    else
    {
        longitudI2C = sprintf(
            (char *)respuestaI2C,
            "I2C ERROR %02X HAL=%u ERR=%08lX\r\n",
            direccionI2C,
            (unsigned int)resultado,
            (unsigned long)HAL_I2C_GetError(&hi2c1)
        );
    }
}

void escribirPCF(uint8_t dato)
{
    // P0-P2 del segundo expansor siempre son entradas.
    if (direccionI2C == 0x21)
        dato |= 0x07;
    if (HAL_I2C_Master_Transmit(
        &hi2c1,
        direccionI2C << 1,
        &dato,
        1,
        20) == HAL_OK)
    {
        estadoPCF[indicePCF()] = dato;
        leerPCF();
    }
    else
    {
        longitudI2C = sprintf(
            (char *)respuestaI2C,
            "I2C ERROR %02X\r\n",
            direccionI2C);
    }
}

void procesarI2C(uint8_t comando)
{
    uint8_t dato = estadoPCF[indicePCF()];

    // Escanear dispositivos
    if (comando == 'H')
    {
        escanearI2C();
    }

    // Leer puertos
    else if (comando == 'I')
    {
        leerPCF();
    }

    // Escribir todos los puertos en alto
    else if (comando == 'J')
    {
        escribirPCF(0xFF);
    }

    // Escribir todos los puertos en bajo
    else if (comando == 'K')
    {
        escribirPCF(0x00);
    }

    // Seleccionar direccion PCF8574
    else if (comando >= 0x80 && comando <= 0x87)
    {
        direccionI2C = 0x20 + (comando - 0x80);
        leerPCF();
    }

    // Seleccionar direccion PCF8574A
    else if (comando >= 0x88 && comando <= 0x8F)
    {
        direccionI2C = 0x38 + (comando - 0x88);
        leerPCF();
    }

    // Colocar un pin en alto
    else if (comando >= 0x90 && comando <= 0x97)
    {
        dato |= (1 << (comando - 0x90));
        escribirPCF(dato);
    }

    // Colocar un pin en bajo
    else if (comando >= 0x98 && comando <= 0x9F)
    {
        dato &= ~(1 << (comando - 0x98));
        escribirPCF(dato);
    }

    // Toggle de un pin
    else if (comando >= 0xA0 && comando <= 0xA7)
    {
        dato ^= (1 << (comando - 0xA0));
        escribirPCF(dato);
    }
}

void actualizarPWM(void)
{
    uint32_t periodo = 1000000UL / frecuenciaPWM;
    __HAL_TIM_SET_AUTORELOAD(&htim3, periodo - 1);
    __HAL_TIM_SET_COMPARE(
        &htim3,
        TIM_CHANNEL_1,
        (periodo * dutyPWM1) / 100
    );
    __HAL_TIM_SET_COMPARE(
        &htim3,
        TIM_CHANNEL_2,
        (periodo * dutyPWM2) / 100
    );
    frecuenciaPWM = 1000000UL / periodo;
}

void procesarPWM(uint8_t comando)
{
    // Frecuencia: 100 Hz a 10 kHz
    if (comando >= 0xA8 && comando <= 0xBB)
    {
        frecuenciaPWM = 100 +
            (uint32_t)(comando - 0xA8) * 100;

        if (comando >= 0xB2)
        {
            frecuenciaPWM =
                (uint32_t)(comando - 0xB2 + 1) * 1000;
        }
    }

    // Ciclo util canal 1: 0% a 100%
    else if (comando >= 0xC0 && comando <= 0xD4)
    {
        dutyPWM1 = (comando - 0xC0) * 5;
    }

    // Ciclo util canal 2: 0% a 100%
    else if (comando >= 0xD5 && comando <= 0xE9)
    {
        dutyPWM2 = (comando - 0xD5) * 5;
    }

    actualizarPWM();
    longitudPWM = snprintf(
        (char *)respuestaPWM,
        sizeof(respuestaPWM),
        "PWM %lu %u %u\r\n",
        (unsigned long)frecuenciaPWM,
        (unsigned int)dutyPWM1,
        (unsigned int)dutyPWM2
    );
}

// Control autonomo de los LEDs mediante el segundo PCF8574.
void atenderPulsadores(void)
{
    static uint32_t ultimo = 0;
    static uint32_t cambio[3] = {0, 0, 0};
    static uint8_t candidato = 0x07, estable = 0x07;
    static uint8_t inicializado = 0;
    uint32_t ahora = HAL_GetTick();
    uint8_t lectura, dato, eventos = 0;

    if (ahora - ultimo < 10) return;
    ultimo = ahora;

    if (!inicializado)
    {
        dato = 0xFF;
        if (HAL_I2C_Master_Transmit(&hi2c1, 0x21 << 1,
                                    &dato, 1, 5) != HAL_OK) return;
        estadoPCF[1] = dato;
        inicializado = 1;
    }

    if (HAL_I2C_Master_Receive(&hi2c1, 0x21 << 1,
                               &lectura, 1, 5) != HAL_OK)
    {
        inicializado = 0;
        candidato = estable = 0x07;
        return;
    }

    for (uint8_t i = 0; i < 3; i++)
    {
        uint8_t mascara = 1U << i;
        if ((lectura ^ candidato) & mascara)
        {
            candidato ^= mascara;
            cambio[i] = ahora;
        }
        else if (((candidato ^ estable) & mascara) &&
                 ahora - cambio[i] >= 30)
        {
            estable ^= mascara;
            if (!(estable & mascara)) eventos |= mascara;
        }
    }

    if (!eventos) return;
    // Prioridad si coinciden: apagar, encender, invertir.
    if (eventos & 0x02) dato = 0xFF;
    else if (eventos & 0x01) dato = 0x00;
    else dato = estadoPCF[0] ^ 0xFF;

    if (HAL_I2C_Master_Transmit(&hi2c1, 0x20 << 1,
                                &dato, 1, 5) == HAL_OK)
        estadoPCF[0] = dato;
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
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USB_DEVICE_Init();

  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);

  // Iniciar ADC con DMA
  if (HAL_ADC_Start_DMA(
      &hadc1,
      (uint32_t *)adcBuffer,
      2 * ADC_BUFFER_SIZE) != HAL_OK)
  {
      Error_Handler();
  }

  // Iniciar temporizador de muestreo
  if (HAL_TIM_Base_Start(&htim2) != HAL_OK)
  {
      Error_Handler();
  }

  /* USER CODE END 2 */
  /* Infinite loop */

  /* USER CODE BEGIN WHILE */
  while (1)
  {

    if (HAL_GetTick() - tiempoLED >= 500)
    {
        tiempoLED = HAL_GetTick();
        HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    }

    atenderPulsadores();

    // Procesamiento de comandos USB
    if (comandoListo == 1)
    {
        uint8_t estadoUSB = USBD_OK;
        switch (comandoUSB)
        {
            case 'P':
                estadoUSB = CDC_Transmit_FS(
                    respuesta, sizeof(respuesta) - 1);
                break;

            case 'A':
                HAL_GPIO_WritePin(LED_1_GPIO_Port,
                    LED_1_Pin, GPIO_PIN_SET);
                estadoUSB = CDC_Transmit_FS(
                    led1On, sizeof(led1On) - 1);
                break;

            case 'B':
                HAL_GPIO_WritePin(LED_1_GPIO_Port,
                    LED_1_Pin, GPIO_PIN_RESET);
                estadoUSB = CDC_Transmit_FS(
                    led1Off, sizeof(led1Off) - 1);
                break;

            case 'C':
                HAL_GPIO_WritePin(LED_2_GPIO_Port,
                    LED_2_Pin, GPIO_PIN_SET);
                estadoUSB = CDC_Transmit_FS(
                    led2On, sizeof(led2On) - 1);
                break;

            case 'D':
                HAL_GPIO_WritePin(LED_2_GPIO_Port,
                    LED_2_Pin, GPIO_PIN_RESET);
                estadoUSB = CDC_Transmit_FS(
                    led2Off, sizeof(led2Off) - 1);
                break;

            case 'E':
                if (!comandoEjecutado)
                {
                    HAL_GPIO_TogglePin(LED_1_GPIO_Port, LED_1_Pin);
                    comandoEjecutado = 1;
                }

                if (HAL_GPIO_ReadPin(LED_1_GPIO_Port, LED_1_Pin))
                    estadoUSB = CDC_Transmit_FS(
                    led1On, sizeof(led1On) - 1);
                else
                    estadoUSB = CDC_Transmit_FS(
                    led1Off, sizeof(led1Off) - 1);
                break;

            case 'F':
                if (!comandoEjecutado)
                {
                    HAL_GPIO_TogglePin(LED_2_GPIO_Port, LED_2_Pin);
                    comandoEjecutado = 1;
                }

                if (HAL_GPIO_ReadPin(LED_2_GPIO_Port, LED_2_Pin))
                    estadoUSB = CDC_Transmit_FS(
                    led2On, sizeof(led2On) - 1);
                else
                    estadoUSB = CDC_Transmit_FS(
                    led2Off, sizeof(led2Off) - 1);
                break;

            case 'Q':
            case 0xEA:
            case 0xEB:
            case 0xEC:
            case 0xED:
            case 0xEE:
                if (!comandoEjecutado)
                {
                    if (comandoUSB != 'Q')
                    {
                        frecuenciaADC = frecuenciasADC[comandoUSB - 0xEA];
                        // ARR precargado: se aplica en el siguiente update.
                        // Descartar dos mitades para evitar bloques mixtos.
                        __disable_irq();
                        adcDescartar = 2;
                        __HAL_TIM_SET_AUTORELOAD(&htim2, 1000000UL / frecuenciaADC - 1);
                        __enable_irq();
                    }
                    longitudADC = (uint16_t)snprintf((char *)respuestaADC,
                        sizeof(respuestaADC), "ADC FS %lu\r\n", (unsigned long)frecuenciaADC);
                    comandoEjecutado = 1;
                }
                estadoUSB = CDC_Transmit_FS(respuestaADC, longitudADC);
                break;

            case 'N':
                if (!comandoEjecutado)
                {
                    adcCompletoListo = 0;
                    adcSolicitud = 1;
                    comandoEjecutado = 1;
                }

                estadoUSB = USBD_BUSY;

                if (adcCompletoListo)
                    estadoUSB = CDC_Transmit_FS((uint8_t *)adcTx, sizeof(adcTx));
                break;

            case 'G':
                {
                    uint8_t e1 = HAL_GPIO_ReadPin(
                        LED_1_GPIO_Port, LED_1_Pin);
                    uint8_t e2 = HAL_GPIO_ReadPin(
                        LED_2_GPIO_Port, LED_2_Pin);

                    if (e1 && e2)
                        estadoUSB = CDC_Transmit_FS(
                        ambosOn, sizeof(ambosOn) - 1);
                    else if (e1)
                        estadoUSB = CDC_Transmit_FS(
                        primeroOn, sizeof(primeroOn) - 1);
                    else if (e2)
                        estadoUSB = CDC_Transmit_FS(
                        segundoOn, sizeof(segundoOn) - 1);
                    else
                        estadoUSB = CDC_Transmit_FS(
                        ambosOff, sizeof(ambosOff) - 1);
                    break;
                }

            default:
                if ((comandoUSB >= 'H' && comandoUSB <= 'K') ||
                    (comandoUSB >= 0x80 && comandoUSB <= 0xA7))
                {
                    if (!comandoEjecutado)
                    {
                        procesarI2C(comandoUSB);
                        comandoEjecutado = 1;
                    }

                    estadoUSB = CDC_Transmit_FS(
                        respuestaI2C,
                        longitudI2C
                    );
                }
                else if (comandoUSB == 'M' ||
                    (comandoUSB >= 0xA8 && comandoUSB <= 0xBB) ||
                    (comandoUSB >= 0xC0 && comandoUSB <= 0xE9))
                {
                    if (!comandoEjecutado)
                    {
                        procesarPWM(comandoUSB);
                        comandoEjecutado = 1;
                    }

                    estadoUSB = CDC_Transmit_FS(
                        respuestaPWM,
                        longitudPWM
                    );
                }
                else
                {
                    estadoUSB = CDC_Transmit_FS(errorComando, sizeof(errorComando) - 1);
                }

                break;
        }

        if (estadoUSB == USBD_OK)
        {
            comandoEjecutado = 0;
            comandoListo = 0;
        }

    } // Cierre del if (comandoListo == 1)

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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;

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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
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
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T2_TRGO;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 2;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;

  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_84CYCLES;

  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = 2;

  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE BEGIN ADC1_Init 2 */
  /* USER CODE END ADC1_Init 2 */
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
  htim2.Init.Prescaler = 95;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 99;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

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
  htim3.Init.Prescaler = 95;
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

  /* USER CODE BEGIN TIM3_Init 2 */
  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);
}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{
  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();
  /* DMA interrupt init */
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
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
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LED_1_Pin|LED_2_Pin, GPIO_PIN_RESET);
  /*Configure GPIO pin : LED_Pin */
  GPIO_InitStruct.Pin = LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_GPIO_Port, &GPIO_InitStruct);
  /*Configure GPIO pins : LED_1_Pin LED_2_Pin */
  GPIO_InitStruct.Pin = LED_1_Pin|LED_2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
static void copiarADC(uint32_t offset)
{
    if (adcDescartar)
    {
        adcDescartar--;
        return;
    }

    if (adcSolicitud)
    {
        for (uint32_t i = 0; i < ADC_BUFFER_SIZE; i++)
            adcTx[i] = adcBuffer[offset + i];
        adcSolicitud = 0;
        adcCompletoListo = 1;
    }
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1) copiarADC(0);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1) copiarADC(ADC_BUFFER_SIZE);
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
