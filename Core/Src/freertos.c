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
#define GRAVITY             9.80665f   /* m/s^2 */
#define MAHONY_KP           1.0f
#define MAHONY_KI           0.3f

#define BARO_PERIOD         20         /* ms, check twice per 25 Hz sample, only use new ones */
#define BARO_DT             0.04f      /* s, time between baro samples (25 Hz) */
#define BARO_CAL_SKIP       30         /* new samples to throw away while the IIR filter settles */
#define BARO_CAL_SAMPLES    25         /* new samples to average for ground level (~1 s) */
#define BARO_PRINT_EVERY    5          /* print every 5th new sample (5 times a second) */
#define BARO_RETARE_BETA    0.01f      /* on the ground: p0 follows the air (~4 s) */

#define FUSE_TAU            1.5f       /* s, how long the accel is trusted before the baro pulls back */
#define FUSE_K1             (3.0f / FUSE_TAU)
#define FUSE_K2             (3.0f / (FUSE_TAU * FUSE_TAU))
#define FUSE_K3             (1.0f / (FUSE_TAU * FUSE_TAU * FUSE_TAU))

#define LOG_QUEUE_LEN       16         /* how many lines can wait to be printed */
#define PRINT_STACK_WORDS   256
#define BUTTON_DEBOUNCE_MS  300
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
static QueueHandle_t logQueueHandle = NULL;
static QueueHandle_t baroQueueHandle = NULL;    /* baro task -> IMU task: newest baro height (m) */
static volatile uint32_t log_dropped = 0;       /* lines thrown away because the queue was full */
static volatile uint8_t armed = 0;              /* toggled by the blue button (B1) */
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
  logQueueHandle  = xQueueCreate(LOG_QUEUE_LEN, sizeof(log_msg_t));
  baroQueueHandle = xQueueCreate(4, sizeof(float));
  if (logQueueHandle == NULL || baroQueueHandle == NULL)
  {
    printf("Queues: not enough heap\r\n");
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
  float sum_g = 0.0f;
  float bias_gx, bias_gy, bias_gz;
  float g_ref;                     /* what the accel reads at rest, in g (about 1.02 on mine) */
  uint16_t n = 0;

  float roll, pitch;
  float dt;
  uint32_t last_cyc, now_cyc;
  mahony_t ahrs;

  float alt = 0.0f;                /* fused height, m */
  float vel = 0.0f;                /* fused climb speed, m/s */
  float acc_bias = 0.0f;           /* learned vertical accel offset, m/s^2 */
  float h_baro;
  uint8_t have_baro = 0;
  uint8_t last_armed = 0;
  char b1[12], b2[12];

  osSemaphoreWait(ImuDrdySemHandle, 0);

  if (!lsm6dso32_init())
  {
    log_printf("LSM6DSO32 not found\r\n");
    for (;;) osDelay(1000);
  }
  log_printf("LSM6DSO32 OK\r\n");

  /* ---------- Tare: keep still, average the gyro and the size of gravity ---------- */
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
    sum_g  += sqrtf((float)d.ax * d.ax + (float)d.ay * d.ay + (float)d.az * d.az) * ACC_G_PER_COUNT;
  }
  bias_gx = (float)sum_gx / CAL_SAMPLES;
  bias_gy = (float)sum_gy / CAL_SAMPLES;
  bias_gz = (float)sum_gz / CAL_SAMPLES;
  g_ref   = sum_g / CAL_SAMPLES;

  log_printf("Gyro bias: %ld %ld %ld mdps   g_ref: %ld mg\r\n",
             (int32_t)(bias_gx * 8.75f),
             (int32_t)(bias_gy * 8.75f),
             (int32_t)(bias_gz * 8.75f),
             (int32_t)(g_ref * 1000.0f));

  /* turn on the cycle counter (for dt) */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  /* starting orientation from the accel */
  osSemaphoreWait(ImuDrdySemHandle, DRDY_TIMEOUT);
  last_cyc = DWT->CYCCNT;
  lsm6dso32_read(&d);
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

    /* accel in g */
    float ax_g = d.ax * ACC_G_PER_COUNT;
    float ay_g = d.ay * ACC_G_PER_COUNT;
    float az_g = d.az * ACC_G_PER_COUNT;

    /* 1. orientation (Mahony) */
    mahony_update(&ahrs,
                  gx_dps * DEG_TO_RAD, gy_dps * DEG_TO_RAD, gz_dps * DEG_TO_RAD,
                  ax_g, ay_g, az_g, dt);
    mahony_get_angles(&ahrs, &roll, &pitch);

    /* 2. vertical acceleration: accel along "up", minus gravity */
    float ux, uy, uz;
    mahony_get_up(&ahrs, &ux, &uy, &uz);
    float a_up = ((ux * ax_g + uy * ay_g + uz * az_g) - g_ref) * GRAVITY;

    /* arming just happened: start height and climb speed from zero */
    if (armed && !last_armed)
    {
      alt = 0.0f;
      vel = 0.0f;
    }
    last_armed = armed;

    /* 3. correct with the baro, whenever a new height arrives */
    if (xQueueReceive(baroQueueHandle, &h_baro, 0) == pdPASS)
    {
      if (!have_baro)
      {
        alt = h_baro;                 /* first baro reading: start from it */
        vel = 0.0f;
        have_baro = 1;
      }
      else
      {
        float err = h_baro - alt;
        alt      += FUSE_K1 * err * BARO_DT;
        vel      += FUSE_K2 * err * BARO_DT;
        acc_bias -= FUSE_K3 * err * BARO_DT;
      }
    }

    /* 4. predict with the accel (only once the baro has given a starting point) */
    if (have_baro)
    {
      vel += (a_up - acc_bias) * dt;
      alt += vel * dt;
    }

    if (HAL_GetTick() - last_rate >= 1000)
    {
      log_printf("Rate: %lu Hz   dt: %lu us   gyro bias: %ld %ld mdps   acc bias: %ld mm/s2   dropped: %lu\r\n",
                 samples, (uint32_t)(dt * 1000000.0f),
                 (int32_t)(-ahrs.ix * RAD_TO_DEG * 1000.0f),
                 (int32_t)(-ahrs.iy * RAD_TO_DEG * 1000.0f),
                 (int32_t)(acc_bias * 1000.0f),
                 log_dropped);
      samples = 0;
      last_rate += 1000;
    }

    if (++count >= PRINT_EVERY)
    {
      count = 0;
      log_printf("Roll %6s  Pitch %6s   |   Fused alt %5ld cm   Climb %5ld cm/s   %s\r\n",
                 deg_str(b1, roll), deg_str(b2, pitch),
                 (int32_t)(alt * 100.0f), (int32_t)(vel * 100.0f),
                 armed ? "ARMED" : "ground");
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
    log_printf("BMP388 not found\r\n");
    for (;;) osDelay(1000);
  }
  if (r == 2)
  {
    log_printf("BMP388 config error\r\n");
    for (;;) osDelay(1000);
  }
  log_printf("BMP388 OK\r\n");

  /* ---------- Tare: average the pressure = 0 m (new samples only) ---------- */
  wake = osKernelSysTick();
  while (n < BARO_CAL_SKIP + BARO_CAL_SAMPLES)
  {
    osDelayUntil(&wake, BARO_PERIOD);
    if (!bmp388_data_ready()) continue;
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

    if (!bmp388_data_ready()) continue;      /* same sample as last time: skip */

    if (!bmp388_read(&p, &t))
    {
      log_printf("BMP388 read failed\r\n");
      continue;
    }

    /* on the ground: let "0 m" follow the air. Armed: freeze it */
    if (!armed)
    {
      p0 += BARO_RETARE_BETA * (p - p0);
    }

    /* standard atmosphere formula: height above p0 */
    alt = 44330.0f * (1.0f - powf(p / p0, 0.1903f));

    xQueueSend(baroQueueHandle, &alt, 0);    /* hand it to the IMU task for the fusion */

    if (++count >= BARO_PRINT_EVERY)
    {
      count = 0;
      log_printf("Baro  P %ld Pa   baro alt %ld cm\r\n",
                 (int32_t)p, (int32_t)(alt * 100.0f));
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
  else if (GPIO_Pin == B1_Pin)
  {
    static uint32_t last_press = 0;
    uint32_t now = HAL_GetTick();

    if (now - last_press > BUTTON_DEBOUNCE_MS)  // ignore switch bounce
    {
      armed = !armed;
      last_press = now;
    }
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