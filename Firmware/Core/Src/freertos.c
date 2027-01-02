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
#include "semphr.h"
#include "usart.h"
#include "lsm6dso32.h"
#include "bmp388.h"
#include "mahony.h"
#include "w25q128.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  char text[160];                  /* one finished line of text */
} log_msg_t;

/* one blackbox record: 32 bytes, stored in the flash as-is */
typedef struct __attribute__((packed))
{
  uint16_t magic;                  /* LOG_MAGIC = valid record (erased flash reads 0xFFFF) */
  uint32_t t_ms;                   /* time since boot */
  int16_t  roll_cd;                /* roll, centidegrees (0.01°) */
  int16_t  pitch_cd;               /* pitch, centidegrees */
  int32_t  alt_mm;                 /* fused height, mm */
  int16_t  climb_mms;              /* climb speed, mm/s */
  int32_t  baro_mm;                /* baro-only height, mm */
  int16_t  ax, ay, az;             /* raw accel counts */
  int16_t  gx, gy, gz;             /* raw gyro counts */
} log_rec_t;

_Static_assert(sizeof(log_rec_t) == 32, "log record must be 32 bytes");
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

#define LOG_EVERY           2          /* log every 2nd IMU sample (~50 Hz) */
#define LOG_MAGIC           0xA55A
#define LOG_LIMIT           (W25Q_TOTAL_SIZE - W25Q_SECTOR_SIZE)  /* keep the last sector spare */
#define LOG_REC_QUEUE_LEN   64         /* ~1.3 s of records can wait while a sector erases */

#define LOG_QUEUE_LEN       16         /* how many text lines can wait to be printed */
#define PRINT_STACK_WORDS   256
#define LOGGER_STACK_WORDS  512
#define BUTTON_DEBOUNCE_MS  300
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
static QueueHandle_t logQueueHandle = NULL;     /* text lines -> print task */
static QueueHandle_t baroQueueHandle = NULL;    /* baro task -> IMU task: newest baro height (m) */
static QueueHandle_t recQueueHandle = NULL;     /* IMU task -> logger task: blackbox records */
static SemaphoreHandle_t spiMutex = NULL;       /* SPI1 is shared by the IMU and the flash */

static volatile uint32_t log_dropped = 0;       /* text lines thrown away because the queue was full */
static volatile uint32_t rec_dropped = 0;       /* records thrown away because the logger fell behind */
static volatile uint8_t  armed = 0;             /* toggled by the blue button (B1) */
static volatile uint8_t  dumping = 0;           /* 1 while the log is being printed */
static volatile uint8_t  log_full = 0;
static volatile uint32_t log_addr = 0;          /* where the next record goes in the flash */
static volatile uint8_t  live_on = 1;           /* 'l' in PuTTY toggles the live lines */
/* USER CODE END Variables */
osThreadId ImuTaskHandle;
osThreadId BaroTaskHandle;
osSemaphoreId ImuDrdySemHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void log_printf(const char *fmt, ...);
static void live_printf(const char *fmt, ...);
static char *deg_str(char *buf, float x);
static void PrintTask(void *argument);
static void LoggerTask(void *argument);
static void spi_lock(void);
static void spi_unlock(void);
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
  spiMutex = xSemaphoreCreateMutex();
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
  recQueueHandle  = xQueueCreate(LOG_REC_QUEUE_LEN, sizeof(log_rec_t));
  if (logQueueHandle == NULL || baroQueueHandle == NULL || recQueueHandle == NULL || spiMutex == NULL)
  {
    printf("Queues/mutex: not enough heap\r\n");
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
  /* logger: below the sensors, above printing */
  if (xTaskCreate(LoggerTask, "Logger", LOGGER_STACK_WORDS, NULL, tskIDLE_PRIORITY + 2, NULL) != pdPASS)
  {
    printf("Logger task: not enough heap\r\n");
  }
  /* printing: lowest priority above idle, only runs when nobody important needs the CPU */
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
  uint8_t log_div = 0;
  uint32_t samples = 0;
  uint32_t last_rate;
  uint8_t ok;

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
  float h_baro = 0.0f;             /* newest baro height, m */
  uint8_t have_baro = 0;
  uint8_t last_armed = 0;
  char b1[12], b2[12];

  osSemaphoreWait(ImuDrdySemHandle, 0);

  spi_lock();
  ok = lsm6dso32_init();
  spi_unlock();
  if (!ok)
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
    spi_lock();
    lsm6dso32_read(&d);
    spi_unlock();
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
  spi_lock();
  lsm6dso32_read(&d);
  spi_unlock();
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

    spi_lock();
    lsm6dso32_read(&d);
    spi_unlock();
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

    /* 5. blackbox: every 2nd sample while armed, hand a record to the logger */
    if (armed && have_baro && ++log_div >= LOG_EVERY)
    {
      log_rec_t rec;

      log_div = 0;
      rec.magic     = LOG_MAGIC;
      rec.t_ms      = HAL_GetTick();
      rec.roll_cd   = (int16_t)(roll * 100.0f);
      rec.pitch_cd  = (int16_t)(pitch * 100.0f);
      rec.alt_mm    = (int32_t)(alt * 1000.0f);
      rec.climb_mms = (int16_t)(vel * 1000.0f);
      rec.baro_mm   = (int32_t)(h_baro * 1000.0f);
      rec.ax = d.ax;  rec.ay = d.ay;  rec.az = d.az;
      rec.gx = d.gx;  rec.gy = d.gy;  rec.gz = d.gz;

      if (xQueueSend(recQueueHandle, &rec, 0) != pdPASS)
      {
        rec_dropped++;                /* logger fell behind: drop rather than make the IMU wait */
      }
    }

    if (HAL_GetTick() - last_rate >= 1000)
    {
      live_printf("Rate: %lu Hz   gyro bias: %ld %ld mdps   acc bias: %ld mm/s2   log: %lu KB   lost: %lu/%lu\r\n",
                  samples,
                  (int32_t)(-ahrs.ix * RAD_TO_DEG * 1000.0f),
                  (int32_t)(-ahrs.iy * RAD_TO_DEG * 1000.0f),
                  (int32_t)(acc_bias * 1000.0f),
                  log_addr / 1024, rec_dropped, log_dropped);
      samples = 0;
      last_rate += 1000;
    }

    if (++count >= PRINT_EVERY)
    {
      count = 0;
      live_printf("Roll %6s  Pitch %6s   |   Fused alt %5ld cm   Climb %5ld cm/s   %s\r\n",
                  deg_str(b1, roll), deg_str(b2, pitch),
                  (int32_t)(alt * 100.0f), (int32_t)(vel * 100.0f),
                  !armed ? "ground" : (log_full ? "ARMED (log full)" : "ARMED + REC"));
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
      live_printf("Baro  P %ld Pa   baro alt %ld cm\r\n",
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

/* ---------------- SPI bus sharing ---------------- */
static void spi_lock(void)
{
  xSemaphoreTake(spiMutex, portMAX_DELAY);
}

static void spi_unlock(void)
{
  xSemaphoreGive(spiMutex);
}

/* ---------------- flash helpers: hold the bus only while sending bytes ---------------- */
static void flash_wait(void)
{
  for (;;)
  {
    uint8_t busy;

    spi_lock();
    busy = w25q_is_busy();
    spi_unlock();
    if (!busy) return;
    osDelay(1);                                 /* bus is free for the IMU while we wait */
  }
}

static void flash_erase_sector(uint32_t addr)
{
  spi_lock();
  w25q_sector_erase_start(addr);
  spi_unlock();
  flash_wait();
}

static void flash_write(uint32_t addr, const uint8_t *data, uint16_t len)
{
  spi_lock();
  w25q_page_program_start(addr, data, len);
  spi_unlock();
  flash_wait();
}

static void flash_read(uint32_t addr, uint8_t *buf, uint16_t len)
{
  spi_lock();
  w25q_read(addr, buf, len);
  spi_unlock();
}

/* find where the old log ends: the first record slot that is still erased */
static uint32_t find_log_end(void)
{
  uint8_t m[2];
  uint32_t addr = 0;

  while (addr < LOG_LIMIT)                      /* whole pages first */
  {
    flash_read(addr, m, 2);
    if (m[0] == 0xFF && m[1] == 0xFF) break;
    addr += W25Q_PAGE_SIZE;
  }
  if (addr == 0) return 0;

  for (uint32_t a = addr - W25Q_PAGE_SIZE; a < addr; a += sizeof(log_rec_t))   /* then inside the last page */
  {
    flash_read(a, m, 2);
    if (m[0] == 0xFF && m[1] == 0xFF) return a;
  }
  return addr;
}

/* send text straight to the UART (only used while dumping, when the print task is quiet) */
static void uart_send(const char *s)
{
  HAL_UART_Transmit(&huart2, (uint8_t *)s, strlen(s), 1000);
}

static void dump_log(void)
{
  log_rec_t r;
  char line[128];
  uint32_t n = 0;

  dumping = 1;                                  /* live lines stop */
  while (uxQueueMessagesWaiting(logQueueHandle) > 0) osDelay(10);
  osDelay(50);                                  /* let the last line finish */

  uart_send("\r\nLOG START\r\nt_ms,roll_cdeg,pitch_cdeg,alt_mm,climb_mms,baro_mm,ax,ay,az,gx,gy,gz\r\n");
  for (uint32_t a = 0; a < log_addr; a += sizeof(log_rec_t))
  {
    flash_read(a, (uint8_t *)&r, sizeof(r));
    if (r.magic != LOG_MAGIC) continue;
    snprintf(line, sizeof(line), "%lu,%d,%d,%ld,%d,%ld,%d,%d,%d,%d,%d,%d\r\n",
             r.t_ms, r.roll_cd, r.pitch_cd, r.alt_mm, r.climb_mms, r.baro_mm,
             r.ax, r.ay, r.az, r.gx, r.gy, r.gz);
    uart_send(line);
    n++;
  }
  snprintf(line, sizeof(line), "LOG END, %lu records\r\n\r\n", n);
  uart_send(line);

  dumping = 0;                                  /* live lines resume */
}

static void erase_log(void)
{
  uint32_t sectors = (log_addr + W25Q_SECTOR_SIZE - 1) / W25Q_SECTOR_SIZE;

  log_printf("Erasing %lu sectors...\r\n", sectors);
  for (uint32_t s = 0; s < sectors; s++)
  {
    flash_erase_sector(s * W25Q_SECTOR_SIZE);
  }
  log_addr = 0;
  log_full = 0;
  log_printf("Log erased\r\n");
}

/* the blackbox: packs records into pages and writes them to the flash */
static void LoggerTask(void *argument)
{
  static uint8_t page[W25Q_PAGE_SIZE];
  uint16_t fill = 0;
  log_rec_t rec;
  uint8_t ok;

  spi_lock();
  ok = w25q_init();
  spi_unlock();
  if (!ok)
  {
    log_printf("Flash not found, logging off\r\n");
    for (;;) osDelay(1000);
  }

  log_addr = find_log_end();
  log_printf("Flash OK, log has %lu records (%lu KB). Keys: d = dump, e = erase, l = live on/off\r\n",
             log_addr / sizeof(log_rec_t), log_addr / 1024);

  for (;;)
  {
    /* 1. collect records into the page buffer */
    if (xQueueReceive(recQueueHandle, &rec, pdMS_TO_TICKS(50)) == pdPASS)
    {
      if (log_addr + fill + sizeof(rec) <= LOG_LIMIT)
      {
        memcpy(&page[fill], &rec, sizeof(rec));
        fill += sizeof(rec);
      }
      else
      {
        log_full = 1;
      }
    }

    /* 2. write when the current flash page is full, or when disarmed with leftovers */
    uint16_t space = W25Q_PAGE_SIZE - (log_addr & 0xFF);
    if (fill > 0 && (fill >= space || !armed))
    {
      if ((log_addr % W25Q_SECTOR_SIZE) == 0)
      {
        flash_erase_sector(log_addr);           /* entering a new sector: erase it first */
      }
      flash_write(log_addr, page, fill);
      log_addr += fill;
      fill = 0;
    }

    /* 3. keys from PuTTY */
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE))
    {
      char c = (char)(huart2.Instance->DR & 0xFF);

      if (c == 'd' || c == 'e')
      {
        if (armed)
        {
          log_printf("Disarm first (blue button)\r\n");
        }
        else if (c == 'd')
        {
          dump_log();
        }
        else
        {
          erase_log();
        }
      }
      else if (c == 'l')
      {
        live_on = !live_on;
        log_printf("Live output %s\r\n", live_on ? "ON" : "OFF");
      }
    }
  }
}

/* formats a line and drops it in the queue (never waits) */
static void log_vprintf(const char *fmt, va_list args)
{
  log_msg_t m;

  if (dumping) return;              /* the dump owns the UART right now */

  vsnprintf(m.text, sizeof(m.text), fmt, args);

  if (logQueueHandle == NULL || xQueueSend(logQueueHandle, &m, 0) != pdPASS)
  {
    log_dropped++;                  /* queue full: drop the line instead of blocking */
  }
}

/* important messages: always shown */
static void log_printf(const char *fmt, ...)
{
  va_list args;

  va_start(args, fmt);
  log_vprintf(fmt, args);
  va_end(args);
}

/* repeating live lines: only shown when live output is on ('l' toggles) */
static void live_printf(const char *fmt, ...)
{
  va_list args;

  if (!live_on) return;

  va_start(args, fmt);
  log_vprintf(fmt, args);
  va_end(args);
}

/* the only task that touches the UART (apart from the dump): takes lines out of the queue and sends them */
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