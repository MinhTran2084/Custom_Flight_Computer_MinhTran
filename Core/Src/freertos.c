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
#include "bmp388.h"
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
#define BARO_PERIOD         40     /* ms, matches the sensor's 25 Hz */
#define BARO_CAL_SKIP       30     /* readings to throw away while the IIR filter settles */
#define BARO_CAL_SAMPLES    25     /* readings to average for ground level (~1 s) */
#define BARO_PRINT_EVERY    5      /* print every 5th reading (5 times a second) */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
osThreadId ImuTaskHandle;
osThreadId BaroTaskHandle;
osSemaphoreId ImuDrdySemHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void print_deg(float x);
/* USER CODE END FunctionPrototypes */

void StartImuTask(void const * argument);
void StartBaroTask(void const * argument);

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

  /* definition and creation of BaroTask */
  osThreadDef(BaroTask, StartBaroTask, osPriorityNormal, 0, 512);
  BaroTaskHandle = osThreadCreate(osThread(BaroTask), NULL);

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
  float bias_gx, bias_gy, bias_gz;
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
  bias_gx = (float)sum_gx / CAL_SAMPLES;
  bias_gy = (float)sum_gy / CAL_SAMPLES;
  bias_gz = (float)sum_gz / CAL_SAMPLES;

  printf("Gyro bias: %ld %ld %ld mdps\r\n",
         (int32_t)(bias_gx * 8.75f),
         (int32_t)(bias_gy * 8.75f),
         (int32_t)(bias_gz * 8.75f));

  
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

/* USER CODE BEGIN Header_StartBaroTask */
/**
* @brief Function implementing the BaroTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartBaroTask */
void StartBaroTask(void const * argument)
{
  /* USER CODE BEGIN StartBaroTask */
  float p, t;
  float p0 = 0.0f;                 /* ground-level pressure */
  float alt;
  uint8_t n = 0;
  uint8_t count = 0;
  uint32_t wake;
  uint8_t r;

  r = bmp388_init();
  if (r == 0)
  {
    printf("BMP388 not found\r\n");
    for (;;) osDelay(1000);
  }
  if (r == 2)
  {
    printf("BMP388 config error\r\n");
    for (;;) osDelay(1000);
  }
  printf("BMP388 OK\r\n");

  /* ---------- Tare: average the pressure = 0 m ---------- */
  wake = osKernelSysTick();
  while (n < BARO_CAL_SKIP + BARO_CAL_SAMPLES)
  {
    osDelayUntil(&wake, BARO_PERIOD);
    if (!bmp388_read(&p, &t)) continue;
    n++;
    if (n <= BARO_CAL_SKIP) continue;
    p0 += p;
  }
  p0 /= BARO_CAL_SAMPLES;
  printf("Ground pressure: %ld Pa\r\n", (int32_t)p0);

  /* ---------- Normal loop ---------- */
  for (;;)
  {
    osDelayUntil(&wake, BARO_PERIOD);

    if (!bmp388_read(&p, &t))
    {
      printf("BMP388 read failed\r\n");
      continue;
    }

    /* standard atmosphere formula: height above where it booted */
    alt = 44330.0f * (1.0f - powf(p / p0, 0.1903f));

    if (++count >= BARO_PRINT_EVERY)
    {
      count = 0;
      printf("Baro  P %ld Pa   T", (int32_t)p);
      print_deg(t);
      printf(" C   Alt %ld cm\r\n", (int32_t)(alt * 100.0f));
    }
  }
  /* USER CODE END StartBaroTask */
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
  if (t < 0)
  {
    t = -t;
    printf(" %4s%ld.%ld", "-", t / 10, t % 10);
  }
  else
  {
    printf(" %4s%ld.%ld", "", t / 10, t % 10);
  }
}
/* USER CODE END Application */
