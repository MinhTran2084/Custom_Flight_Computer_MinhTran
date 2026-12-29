/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <math.h>
#include "lsm6dso32.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE BEGIN PD */
#define PRINT_EVERY   10
#define DRDY_TIMEOUT  100
#define CAL_SKIP      20    /* samples to throw away while the gyro settles */
#define CAL_SAMPLES   200   /* samples to average for the bias (~2 s) */
#define ALPHA               0.98f      /* 98% gyro, 2% accel */
#define GYRO_DPS_PER_COUNT  0.00875f   /* 8.75 mdps per count */
#define RAD_TO_DEG          57.29578f
/* USER CODE END PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
osThreadId ImuTaskHandle;
osSemaphoreId ImuDrdySemHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void print_deg(float x);
/* USER CODE END FunctionPrototypes */

void StartImuTask(void const * argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* Hook prototypes */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName);

/* USER CODE BEGIN 4 */
__weak void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName)
{
  printf("Stack overflow in %s\r\n", (char *)pcTaskName);
  while (1);
}
/* USER CODE END 4 */

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* Create the semaphores(s) */
  /* definition and creation of ImuDrdySem */
  osSemaphoreDef(ImuDrdySem);
  ImuDrdySemHandle = osSemaphoreCreate(osSemaphore(ImuDrdySem), 1);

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
  /* definition and creation of ImuTask */
  osThreadDef(ImuTask, StartImuTask, osPriorityAboveNormal, 0, 512);
  ImuTaskHandle = osThreadCreate(osThread(ImuTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartImuTask */
/**
  * @brief  Function implementing the ImuTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartImuTask */
void StartImuTask(void const * argument)
{
  /* USER CODE BEGIN StartImuTask */
  lsm6dso32_raw_t d;
  uint8_t count = 0;
  uint32_t samples = 0;
  uint32_t last_rate;

  int32_t sum_gx = 0, sum_gy = 0, sum_gz = 0;
  int16_t bias_gx, bias_gy, bias_gz;
  uint16_t n = 0;
  
  float roll_acc, pitch_acc;      /* angle from accel only */
  float roll_gyro, pitch_gyro;    /* angle from gyro only */
  float roll, pitch;              /* fused */
  float dt;
  uint32_t last_cyc, now_cyc;

  osSemaphoreWait(ImuDrdySemHandle, 0);

  if (!lsm6dso32_init())
  {
    printf("LSM6DSO32 not found\r\n");
    for (;;) osDelay(1000);
  }
  printf("LSM6DSO32 OK\r\n");

  /* ---------- Tare: keep still, average the gyro ---------- */
  printf("Calibrating gyro, keep the board still...\r\n");
  while (n < CAL_SKIP + CAL_SAMPLES)
  {
    if (osSemaphoreWait(ImuDrdySemHandle, DRDY_TIMEOUT) != osOK)
    {
      printf("No data-ready during calibration\r\n");
      continue;
    }
    lsm6dso32_read(&d);
    n++;

    if (n <= CAL_SKIP) continue;      /* throw away the first few */

    sum_gx += d.gx;
    sum_gy += d.gy;
    sum_gz += d.gz;
  }
  bias_gx = sum_gx / CAL_SAMPLES;
  bias_gy = sum_gy / CAL_SAMPLES;
  bias_gz = sum_gz / CAL_SAMPLES;

  printf("Gyro bias: %ld %ld %ld mdps\r\n",
         (int32_t)bias_gx * 875 / 100,
         (int32_t)bias_gy * 875 / 100,
         (int32_t)bias_gz * 875 / 100);

  
  /* turn on the cycle counter (for dt) */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  /* starting angle from the accel */
  osSemaphoreWait(ImuDrdySemHandle, DRDY_TIMEOUT);
  last_cyc = DWT->CYCCNT;
  lsm6dso32_read(&d);
  roll  = roll_gyro  = atan2f(d.ay, d.az) * RAD_TO_DEG;
  pitch = pitch_gyro = atan2f(-d.ax, sqrtf((float)d.ay * d.ay + (float)d.az * d.az)) * RAD_TO_DEG;

  /* ---------- Normal loop ---------- */
  last_rate = HAL_GetTick();
  for (;;)
  {
    if (osSemaphoreWait(ImuDrdySemHandle, DRDY_TIMEOUT) != osOK)
    {
      printf("No data-ready for %d ms\r\n", DRDY_TIMEOUT);
      continue;
    }

        /* dt = time since the last sample, in seconds */
    now_cyc = DWT->CYCCNT;
    dt = (float)(now_cyc - last_cyc) / SystemCoreClock;
    last_cyc = now_cyc;

    lsm6dso32_read(&d);
    samples++;

    /* gyro: subtract bias, convert to degrees per second */
    float gx_dps = (d.gx - bias_gx) * GYRO_DPS_PER_COUNT;
    float gy_dps = (d.gy - bias_gy) * GYRO_DPS_PER_COUNT;

    /* 1. accel only */
    roll_acc  = atan2f(d.ay, d.az) * RAD_TO_DEG;
    pitch_acc = atan2f(-d.ax, sqrtf((float)d.ay * d.ay + (float)d.az * d.az)) * RAD_TO_DEG;

    /* 2. gyro only: theta = theta + omega * dt */
    roll_gyro  += gx_dps * dt;
    pitch_gyro += gy_dps * dt;

    /* 3. fused */
    roll  = ALPHA * (roll  + gx_dps * dt) + (1.0f - ALPHA) * roll_acc;
    pitch = ALPHA * (pitch + gy_dps * dt) + (1.0f - ALPHA) * pitch_acc;

    if (HAL_GetTick() - last_rate >= 1000)
    {
      printf("Rate: %lu Hz   dt: %lu us\r\n", samples, (uint32_t)(dt * 1000000.0f));
      samples = 0;
      last_rate += 1000;
    }

    if (++count >= PRINT_EVERY)
    {
      count = 0;
      printf("Roll  acc");  print_deg(roll_acc);
      printf("  gyro");     print_deg(roll_gyro);
      printf("  fused");    print_deg(roll);
      printf("   |   Pitch  acc"); print_deg(pitch_acc);
      printf("  gyro");     print_deg(pitch_gyro);
      printf("  fused");    print_deg(pitch);
      printf("\r\n");
    }
  }
  /* USER CODE END StartImuTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == LSM_INT1_Pin && ImuDrdySemHandle != NULL)
  {
    osSemaphoreRelease(ImuDrdySemHandle);       // "new sample ready": wake the IMU task
  }
}

/* prints a float as e.g. " -12.3" (nano printf can't do %f) */
static void print_deg(float x)
{
  int32_t t = (int32_t)(x * 10.0f);
  char sign = ' ';
  if (t < 0) { sign = '-'; t = -t; }
  printf(" %c%3ld.%ld", sign, t / 10, t % 10);
}
/* USER CODE END Application */