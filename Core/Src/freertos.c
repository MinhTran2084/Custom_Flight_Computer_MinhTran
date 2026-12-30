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
#include <stdarg.h>
#include <string.h>
#include <math.h>
#include "queue.h"
#include "usart.h"
#include "lsm6dso32.h"
#include "bmp388.h"
#include "mahony.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  char text[160];                  /* one finished line of text */
} log_msg_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define PRINT_EVERY         10
#define DRDY_TIMEOUT        100
#define CAL_SKIP            20         /* samples to throw away while the gyro settles */
#define CAL_SAMPLES         200        /* samples to average for the bias (~2 s) */
#define GYRO_DPS_PER_COUNT  0.00875f   /* 8.75 mdps per count */
#define ACC_G_PER_COUNT     0.000122f  /* 0.122 mg per count at ±4 g */
#define RAD_TO_DEG          57.29578f
#define DEG_TO_RAD          0.0174533f
#define MAHONY_KP           1.0f
#define MAHONY_KI           0.3f
#define BARO_PERIOD         40         /* ms, matches the sensor's 25 Hz */
#define BARO_CAL_SKIP       30         /* readings to throw away while the IIR filter settles */
#define BARO_CAL_SAMPLES    25         /* readings to average for ground level (~1 s) */
#define BARO_PRINT_EVERY    5          /* print every 5th reading (5 times a second) */
#define LOG_QUEUE_LEN       16         /* how many lines can wait to be printed */
#define PRINT_STACK_WORDS   256
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
static QueueHandle_t logQueueHandle = NULL;
static volatile uint32_t log_dropped = 0;   /* lines thrown away because the queue was full */
/* USER CODE END Variables */
osThreadId ImuTaskHandle;
osThreadId BaroTaskHandle;
osSemaphoreId ImuDrdySemHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void log_printf(const char *fmt, ...);
static char *deg_str(char *buf, float x);
static void PrintTask(void *argument);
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
  printf("Stack overflow in %s\r\n", (char *)pcTaskName);   /* emergency: print directly */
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
  logQueueHandle = xQueueCreate(LOG_QUEUE_LEN, sizeof(log_msg_t));
  if (logQueueHandle == NULL)
  {
    printf("Log queue: not enough heap\r\n");
  }
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of ImuTask */
  osThreadDef(ImuTask, StartImuTask, osPriorityAboveNormal, 0, 512);
  ImuTaskHandle = osThreadCreate(osThread(ImuTask), NULL);

  /* definition and creation of BaroTask */
  osThreadDef(BaroTask, StartBaroTask, osPriorityNormal, 0, 512);
  BaroTaskHandle = osThreadCreate(osThread(BaroTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* lowest priority above idle: only runs when nobody important needs the CPU */
  if (xTaskCreate(PrintTask, "Print", PRINT_STACK_WORDS, NULL, tskIDLE_PRIORITY + 1, NULL) != pdPASS)
  {
    printf("Print task: not enough heap\r\n");
  }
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
  float roll, pitch;              /* Mahony */
  float dt;
  uint32_t last_cyc, now_cyc;
  mahony_t ahrs;
  char b1[12], b2[12], b3[12], b4[12], b5[12], b6[12];

  osSemaphoreWait(ImuDrdySemHandle, 0);

  if (!lsm6dso32_init())
  {
    log_printf("LSM6DSO32 not found\r\n");
    for (;;) osDelay(1000);
  }
  log_printf("LSM6DSO32 OK\r\n");

  /* ---------- Tare: keep still, average the gyro ---------- */
  log_printf("Calibrating gyro, keep the board still...\r\n");
  while (n < CAL_SKIP + CAL_SAMPLES)
  {
    if (osSemaphoreWait(ImuDrdySemHandle, DRDY_TIMEOUT) != osOK)
    {
      log_printf("No data-ready during calibration\r\n");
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

  log_printf("Gyro bias: %ld %ld %ld mdps\r\n",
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
  roll_gyro  = atan2f(d.ay, d.az) * RAD_TO_DEG;
  pitch_gyro = atan2f(-d.ax, sqrtf((float)d.ay * d.ay + (float)d.az * d.az)) * RAD_TO_DEG;
  mahony_init(&ahrs, MAHONY_KP, MAHONY_KI,
              d.ax * ACC_G_PER_COUNT, d.ay * ACC_G_PER_COUNT, d.az * ACC_G_PER_COUNT);

  /* ---------- Normal loop ---------- */
  last_rate = HAL_GetTick();
  for (;;)
  {
    if (osSemaphoreWait(ImuDrdySemHandle, DRDY_TIMEOUT) != osOK)
    {
      log_printf("No data-ready for %d ms\r\n", DRDY_TIMEOUT);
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
    float gz_dps = (d.gz - bias_gz) * GYRO_DPS_PER_COUNT;

    /* 1. accel only */
    roll_acc  = atan2f(d.ay, d.az) * RAD_TO_DEG;
    pitch_acc = atan2f(-d.ax, sqrtf((float)d.ay * d.ay + (float)d.az * d.az)) * RAD_TO_DEG;

    /* 2. gyro only: theta = theta + omega * dt */
    roll_gyro  += gx_dps * dt;
    pitch_gyro += gy_dps * dt;

    /* 3. Mahony */
    mahony_update(&ahrs,
                  gx_dps * DEG_TO_RAD, gy_dps * DEG_TO_RAD, gz_dps * DEG_TO_RAD,
                  d.ax * ACC_G_PER_COUNT, d.ay * ACC_G_PER_COUNT, d.az * ACC_G_PER_COUNT,
                  dt);
    mahony_get_angles(&ahrs, &roll, &pitch);

    if (HAL_GetTick() - last_rate >= 1000)
    {
      log_printf("Rate: %lu Hz   dt: %lu us   learned bias: %ld %ld mdps   dropped: %lu\r\n",
                 samples, (uint32_t)(dt * 1000000.0f),
                 (int32_t)(-ahrs.ix * RAD_TO_DEG * 1000.0f),
                 (int32_t)(-ahrs.iy * RAD_TO_DEG * 1000.0f),
                 log_dropped);
      samples = 0;
      last_rate += 1000;
    }

    if (++count >= PRINT_EVERY)
    {
      count = 0;
      log_printf("Roll  acc %6s  gyro %6s  mahony %6s   |   Pitch  acc %6s  gyro %6s  mahony %6s\r\n",
                 deg_str(b1, roll_acc),  deg_str(b2, roll_gyro),  deg_str(b3, roll),
                 deg_str(b4, pitch_acc), deg_str(b5, pitch_gyro), deg_str(b6, pitch));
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
  char tb[12];

  r = bmp388_init();
  if (r == 0)
  {
    log_printf("BMP388 not found\r\n");
    for (;;) osDelay(1000);
  }
  if (r == 2)
  {
    log_printf("BMP388 config error\r\n");
    for (;;) osDelay(1000);
  }
  log_printf("BMP388 OK\r\n");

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
  log_printf("Ground pressure: %ld Pa\r\n", (int32_t)p0);

  /* ---------- Normal loop ---------- */
  for (;;)
  {
    osDelayUntil(&wake, BARO_PERIOD);

    if (!bmp388_read(&p, &t))
    {
      log_printf("BMP388 read failed\r\n");
      continue;
    }

    /* standard atmosphere formula: height above where it booted */
    alt = 44330.0f * (1.0f - powf(p / p0, 0.1903f));

    if (++count >= BARO_PRINT_EVERY)
    {
      count = 0;
      log_printf("Baro  P %ld Pa   T %s C   Alt %ld cm\r\n",
                 (int32_t)p, deg_str(tb, t), (int32_t)(alt * 100.0f));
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

/* like printf, but only formats the line and drops it in the queue (never waits) */
static void log_printf(const char *fmt, ...)
{
  log_msg_t m;
  va_list args;

  va_start(args, fmt);
  vsnprintf(m.text, sizeof(m.text), fmt, args);
  va_end(args);

  if (logQueueHandle == NULL || xQueueSend(logQueueHandle, &m, 0) != pdPASS)
  {
    log_dropped++;                  /* queue full: drop the line instead of blocking */
  }
}

/* the only task that touches the UART: takes lines out of the queue and sends them */
static void PrintTask(void *argument)
{
  log_msg_t m;

  for (;;)
  {
    if (xQueueReceive(logQueueHandle, &m, portMAX_DELAY) == pdPASS)
    {
      HAL_UART_Transmit(&huart2, (uint8_t *)m.text, strlen(m.text), 100);
    }
  }
}

/* writes a float as e.g. "-12.3" into buf (nano printf can't do %f) */
static char *deg_str(char *buf, float x)
{
  int32_t t = (int32_t)(x * 10.0f);
  const char *sign = "";

  if (t < 0)
  {
    sign = "-";
    t = -t;
  }
  snprintf(buf, 12, "%s%ld.%ld", sign, t / 10, t % 10);
  return buf;
}
/* USER CODE END Application */