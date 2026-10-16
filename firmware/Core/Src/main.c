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
#include "adc.h"
#include "i2c.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include <stdio.h>
#include "soft_i2c.h"
#include "mpu6050.h"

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

static uint8_t mpu_ready = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// write usart func
int _write(int fd, char *p, int n)
{
    (void)fd;
    
    HAL_UART_Transmit(&huart2, (uint8_t *)p, n, HAL_MAX_DELAY);
    return n;
}

// MPU6050 functions
static void PrintAccelG(int16_t raw)
{
    int32_t milli_g = ((int32_t)raw * 1000) / 16384;

    if (milli_g < 0)
    {
        printf("-");
        milli_g = -milli_g;
    }

    printf("%ld.%03ld", (long)(milli_g / 1000), (long)(milli_g % 1000));
}

static void PrintFixed2(int32_t value)
{
    if (value < 0)
    {
        printf("-");
        value = -value;
    }

    printf("%ld.%02ld", (long)(value / 100), (long)(value % 100));
}

// MPU6050 Gyro dps
static void PrintGyroDps(int16_t raw)
{
    int32_t centi_dps = ((int32_t)raw * 100) / 131;
    PrintFixed2(centi_dps);
}

// MPU6050 temperature in C*
static void PrintTemperatureC(int16_t raw)
{
    int32_t centi_c = ((int32_t)raw * 100) / 340 + 3653;
    PrintFixed2(centi_c);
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
  MX_ADC1_Init();
  // MX_I2C1_Init(); //changed to SoftI2C
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  printf("Nucleo started!\r\n");
  printf("MPU6050 self-test\r\n");

  if(!SoftI2C_Init())
  {
      printf("Selftest I2C: ERROR\r\n");
  }
  else
  {
      printf("Selftest I2C: OK\r\n");

      uint8_t id = 0;

      if(!MPU6050_ReadID(&id))
      {
          printf("Selftest MPU6050 ID: ERROR\r\n");
      }
      else
      {
          printf("Selftest MPU6050 ID: OK, ID = 0x%02X\r\n", id);

          if(id == 0x68 && MPU6050_Init())
          {
              mpu_ready = 1;
              printf("Selftest MPU6050 Init: OK\r\n");
          }
          else
          {
              printf("Selftest MPU6050 Init: ERROR\r\n");
          }
      }
  }

  

  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED_GREEN);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  // BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    //Usart2 check
    // HAL_Delay(1000); 
    // printf("tick %lu\r\n", HAL_GetTick());

    // uint32_t adc = 0;

    // //ADC init
    // HAL_ADC_Start(&hadc1);
    // HAL_ADC_PollForConversion(&hadc1, 100);
    // adc = HAL_ADC_GetValue(&hadc1);
    // HAL_ADC_Stop(&hadc1);

    // // button state
    // GPIO_PinState button = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4);

    // // button | GREEN_LED | ADC check togethr
    // if (button == GPIO_PIN_RESET)
    // {
    //   HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
    //   printf("Button pressed | LED ON | ADC: %lu\r\n", adc);
    // }
    // else
    // {
    //   HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
    //   printf("Button released | LED OFF | ADC: %lu\r\n", adc);
    // }

    // // MPU check
    // if (HAL_I2C_IsDeviceReady(&hi2c1, 0x68 << 1, 3, 100) == HAL_OK)
    // {
    //     printf("MPU6050 found\r\n");
    // }
    // else
    // {
    //     printf("MPU6050 not found\r\n");
    // }

    //Read accel
    MPU6050_Data_t data;

    if (mpu_ready && MPU6050_ReadAll(&data))
    {
        printf(
            "Accel: X=%d Y=%d Z=%d\r\n",
            (int)data.accel.x,
            (int)data.accel.y,
            (int)data.accel.z
        );

        printf("Accel_G: X=");
        PrintAccelG(data.accel.x);
        printf(" Y=");
        PrintAccelG(data.accel.y);
        printf(" Z=");
        PrintAccelG(data.accel.z);
        printf("\r\n");

        printf(
            "Gyro raw: X=%d Y=%d Z=%d\r\n",
            (int)data.gyro.x,
            (int)data.gyro.y,
            (int)data.gyro.z
        );

        printf("Gyro dps: X=");
        PrintGyroDps(data.gyro.x);

        printf(" Y=");
        PrintGyroDps(data.gyro.y);

        printf(" Z=");
        PrintGyroDps(data.gyro.z);

        printf("\r\n");

        printf("Temperature raw: %d\r\n", (int)data.temperature);

        printf("Temperature C: ");
        PrintTemperatureC(data.temperature);
        printf("\r\n");
    }
    else
    {
        printf("MPU6050 unavailable or read error\r\n");
    }

    HAL_Delay(2000);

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

  __HAL_FLASH_SET_LATENCY(FLASH_LATENCY_1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSE;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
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
