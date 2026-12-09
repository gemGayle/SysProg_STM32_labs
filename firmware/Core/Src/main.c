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
#include <string.h>

#include <stdarg.h>

#include "soft_i2c.h"
#include "mpu6050.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "queue.h"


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

typedef enum
{
    SYSTEM_DISARMED = 0,
    SYSTEM_ARMED = 1
} SystemState_t;

/* cached periph values */
static uint32_t adc_value = 0;

static GPIO_PinState button_state = GPIO_PIN_SET;
static SystemState_t system_state = SYSTEM_DISARMED;

static MPU6050_Data_t mpu_data;
static uint8_t mpu_data_valid = 0;

/* task periods ms */
#define BUTTON_PERIOD_MS 10U
#define ADC_PERIOD_MS 100U
#define MPU_PERIOD_MS 500U
#define UART_PERIOD_MS 3600U

#define BUTTON_DEBOUNCE_MS 10U
#define TILT_THRESHOLD_MG 500
#define TILT_RESET_MG     400

/* Button debouncing */
static GPIO_PinState last_raw_button = GPIO_PIN_SET;
static uint32_t button_change_time = 0;
static uint8_t button_press_handled = 0;

/* SHOCK detect */
static uint32_t shock_threshold_mg = 1300U;
static uint8_t shock_active = 0;
static uint32_t shock_count = 0;

/* TILT detec */
static uint8_t tilt_active = 0;
static uint32_t tilt_count = 0;

/* LED */
#define LED_EVENT_DURATION_MS 2000U
#define LED_BLINK_PERIOD_MS    200U

static uint8_t led_event_active = 0;
static uint32_t led_event_start = 0;

/* Event log */
#define EVENT_LOG_CAPACITY 16U

typedef enum
{
    EVENT_SHOCK = 0,
    EVENT_TILT = 1
} EventType_t;

typedef struct
{
    EventType_t type;
    uint32_t timestamp_ms;
} EventRecord_t;

static EventRecord_t event_log[EVENT_LOG_CAPACITY];

static uint8_t event_log_head = 0;
static uint8_t event_log_count = 0;
static uint32_t event_total_count = 0;

/* UART commands */
#define UART_CMD_BUFFER_SIZE 32U

static char uart_cmd_buffer[UART_CMD_BUFFER_SIZE];
static uint8_t uart_cmd_length = 0;
static uint8_t uart_cmd_overflow = 0;

/* Task timing metrics */
typedef struct
{
  uint32_t count;
  uint32_t min_ms;
  uint32_t max_ms;
  uint64_t sum_ms;
} TaskMetrics_t;

static TaskMetrics_t mpu_time = {0};
static TaskMetrics_t report_time = {0};

static TaskMetrics_t mpu_late = {0};
static TaskMetrics_t report_late = {0};

static TaskMetrics_t button_late = {0};
static TaskMetrics_t button_time_us = {0};

static TaskMetrics_t adc_late = {0};
static TaskMetrics_t adc_time_us = {0};

/* Missed task periods */
static uint32_t button_missed = 0;
static uint32_t adc_missed = 0;
static uint32_t mpu_missed = 0;
static uint32_t uart_missed = 0;

/* metrix snap */
#define METRICS_SNAPSHOT_MS 60000U

/* cpu load */
typedef struct
{
  uint64_t button_us;
  uint64_t adc_us;
  uint64_t mpu_us;
  uint64_t report_us;
} TaskBusy_t;

static TaskBusy_t task_busy = {0};

typedef struct
{
  uint32_t count;
  uint32_t total_us;
  uint32_t max_us;
  uint32_t ticks;
} KernelStats_t;

typedef struct
{
  uint32_t count;
  uint32_t total_us;
  uint32_t max_us;
} SysTickStats_t;

typedef struct
{
  TaskMetrics_t button_late;
  TaskMetrics_t button_time_us;

  TaskMetrics_t adc_late;
  TaskMetrics_t adc_time_us;

  TaskMetrics_t mpu_time;
  TaskMetrics_t mpu_late;

  TaskMetrics_t report_time;
  TaskMetrics_t report_late;

  TaskMetrics_t button_jitter;
  TaskMetrics_t adc_jitter;

  uint32_t button_missed;
  uint32_t adc_missed;
  uint32_t mpu_missed;
  uint32_t uart_missed;

  uint32_t captured_at_ms;
  uint8_t valid;

  TaskBusy_t task_busy;
  TaskStatus_t cpu_tasks[8];
  UBaseType_t cpu_count;
  uint32_t cpu_total_us;

  KernelStats_t kernel_stats;
  SysTickStats_t systick_stats;
} MetricsSnapshot_t;

void Metrics_GetSysTickStats(uint32_t *count, uint32_t *total_us, uint32_t *max_us);

static MetricsSnapshot_t metrics_snapshot = {0};

/* jitter and Super Loop timing */
static TaskMetrics_t button_jitter = {0};
static TaskMetrics_t adc_jitter = {0};

/* stack painting */
#define STACK_PAINT_PATTERN 0xA5A5A5A5UL
#define STACK_GUARD_BYTES   128U

extern uint32_t _sstack;
extern uint32_t _estack;

static uintptr_t stack_paint_top = 0U;
static uint8_t stack_paint_ready = 0U;

/* FreeRTOS task handles */
static TaskHandle_t button_handle = NULL;
static TaskHandle_t adc_handle = NULL;
static TaskHandle_t mpu_handle = NULL;
static TaskHandle_t uart_handle = NULL;
static TaskHandle_t report_handle = NULL;

static SemaphoreHandle_t uart_mutex = NULL;

void Metrics_GetKernelStats(uint32_t *count, uint32_t *total_us, uint32_t *max_us, uint32_t *ticks);

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

static void StackPaint_Init(void);
static void StackPaint_Print(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// write usart func
int _write(int fd, char *p, int n)
{
  (void)fd;

  BaseType_t use_mutex = uart_mutex != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING;

  if (use_mutex)
  {
    xSemaphoreTakeRecursive(uart_mutex, portMAX_DELAY);
  }

  HAL_UART_Transmit(&huart2, (uint8_t *)p, n, HAL_MAX_DELAY);

  if (use_mutex)
  {
    xSemaphoreGiveRecursive(uart_mutex);
  }

  return n;
}


static int Uart_Printf(const char *format, ...)
{
  va_list args;
  int result;

  BaseType_t use_mutex = uart_mutex != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING;

  if (use_mutex)
  {
    xSemaphoreTakeRecursive(uart_mutex, portMAX_DELAY);
  }

  va_start(args, format);
  result = vprintf(format, args);
  va_end(args);

  if (use_mutex)
  {
    xSemaphoreGiveRecursive(uart_mutex);
  }

  return result;
}

#define printf(...) Uart_Printf(__VA_ARGS__)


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

/* read potentiometer */
static void adc_task(void)
{
  if (HAL_ADC_Start(&hadc1) == HAL_OK)
  {
      if (HAL_ADC_PollForConversion(&hadc1, 100) == HAL_OK)
      {
          adc_value = HAL_ADC_GetValue(&hadc1);

          // adc 0 - 4095, shock = 1300 - 2500mg
          shock_threshold_mg = 1300U + ((adc_value * 1200U) / 4095U);
      }
      HAL_ADC_Stop(&hadc1);
  }
}

/* read button and control LED */
static void button_task(void)
{
  GPIO_PinState current = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4);
    uint32_t now = HAL_GetTick();

  /* detect change of raw button signal */
  if (current != last_raw_button)
  {
    button_change_time = now;
    last_raw_button = current;
  }

  if ((uint32_t)(now - button_change_time) >= BUTTON_DEBOUNCE_MS)
  {
    if (current == GPIO_PIN_RESET && !button_press_handled)
    {
       button_press_handled = 1;

      system_state = (system_state == SYSTEM_DISARMED) ? SYSTEM_ARMED : SYSTEM_DISARMED;
      printf("SYSTEM STATE: %s\r\n", system_state == SYSTEM_ARMED ? "ARMED" : "DISARMED");
    }

    if (current == GPIO_PIN_SET)
    {
      button_press_handled = 0;
    }
    button_state = current;
  }

}

// Log event
static void EventLog_Add(EventType_t type)
{
  event_log[event_log_head].type = type;
  event_log[event_log_head].timestamp_ms = HAL_GetTick();

  event_log_head = (uint8_t)((event_log_head + 1U) % EVENT_LOG_CAPACITY);

  if (event_log_count < EVENT_LOG_CAPACITY)
  {
    event_log_count++;
  }
  event_total_count++;
}

static void led_event_trigger(void)
{
    led_event_active = 1;
    led_event_start = HAL_GetTick();
}

static void led_task(void)
{
  uint32_t now = HAL_GetTick();

  if (system_state == SYSTEM_DISARMED)
  {
    led_event_active = 0;
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
    return;
  }

  if (led_event_active)
  {
    uint32_t elapsed = (uint32_t)(now - led_event_start);

    if (elapsed < LED_EVENT_DURATION_MS)
    {
      GPIO_PinState led_state = ((elapsed / LED_BLINK_PERIOD_MS) % 2U == 0U) ? GPIO_PIN_RESET : GPIO_PIN_SET;
      HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, led_state);
      return;
    }
      
    led_event_active = 0;
  }

  /* Norm ARMED indication */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
}

/* shock detect task */  
static void shock_task(void)
{
  if (system_state != SYSTEM_ARMED || !mpu_data_valid)
  {
    shock_active = 0;
      return;
  }

  /* Convert raw to mg */
  int32_t ax = ((int32_t)mpu_data.accel.x * 1000) / 16384;
  int32_t ay = ((int32_t)mpu_data.accel.y * 1000) / 16384;
  int32_t az = ((int32_t)mpu_data.accel.z * 1000) / 16384;

  /* squared magnitude, not sqrt() and floating point */
  uint32_t magnitude_sq = (uint32_t)(ax * ax + ay * ay + az * az);

  uint32_t threshold_sq = shock_threshold_mg * shock_threshold_mg;

  if (magnitude_sq >= threshold_sq)
  {
    if (!shock_active)
    {
      shock_active = 1;
      shock_count++;

      EventLog_Add(EVENT_SHOCK);
      led_event_trigger();

      printf("EVENT: SHOCK | time=%lu ms | threshold=%lu mg | count=%lu\r\n",(unsigned long)HAL_GetTick(),(unsigned long)shock_threshold_mg,(unsigned long)shock_count);
    }
  }
  else
  {
    shock_active = 0;
  }
}

/* tilt detect task */  
static void tilt_task(void)
{
  if (system_state != SYSTEM_ARMED || !mpu_data_valid)
  {
    tilt_active = 0;
    return;
  }

  /* convert acc to mg */
  int32_t ax = ((int32_t)mpu_data.accel.x * 1000) / 16384;
  int32_t ay = ((int32_t)mpu_data.accel.y * 1000) / 16384;
  int32_t az = ((int32_t)mpu_data.accel.z * 1000) / 16384;

  /* total acc squared */
  int32_t magnitude_sq = ax * ax + ay * ay + az * az;

  /* 0.8g to 1.2g */
  if (magnitude_sq < 800 * 800 || magnitude_sq > 1200 * 1200)
  {
    return;
  }

  /* Horizontal acc squared */
  int32_t horizontal_sq = ax * ax + ay * ay;

  if (!tilt_active)
  {
    if (horizontal_sq >= TILT_THRESHOLD_MG * TILT_THRESHOLD_MG)
    {
      tilt_active = 1;
      tilt_count++;

      EventLog_Add(EVENT_TILT);
      
      led_event_trigger();

      printf("EVENT: TILT | time=%lu ms | count=%lu\r\n", (unsigned long)HAL_GetTick(),(unsigned long)tilt_count);
    }
  }
  else
  {
    if (horizontal_sq <= TILT_RESET_MG * TILT_RESET_MG)
    {
      tilt_active = 0;
    }
  }
}

/* read mpu6050 & save last valid measurement*/
static void mpu_task(void)
{
  if (!mpu_ready)
  {
      mpu_data_valid = 0;
      return;
  }

  if (MPU6050_ReadAll(&mpu_data))
  {
      mpu_data_valid = 1;
      shock_task();
      tilt_task();
  }
  else
  {
      mpu_data_valid = 0;
      shock_active = 0;
      tilt_active = 0;
  }
}

static void EventLog_Print(void)
{
    printf("\r\n--- EVENT LOG (%u/%u) ---\r\n", (unsigned int)event_log_count, (unsigned int)EVENT_LOG_CAPACITY);

    uint8_t start = (uint8_t)((event_log_head + EVENT_LOG_CAPACITY - event_log_count) % EVENT_LOG_CAPACITY);

    for (uint8_t i = 0; i < event_log_count; i++)
    {
        uint8_t index = (uint8_t)((start + i) % EVENT_LOG_CAPACITY);

        EventRecord_t *event = &event_log[index];

        printf("%u. %s | time=%lu ms\r\n", (unsigned int)(i + 1U), event->type == EVENT_SHOCK ? "SHOCK" : "TILT", (unsigned long)event->timestamp_ms);
    }

    printf("-------------------------\r\n");
}



static uint32_t Metrics_Micros(void)
{
  static uint32_t last_us = 0U;

  uint32_t primask = __get_PRIMASK();
  uint32_t ms;
  uint32_t us;
  uint32_t pending_after;

  __disable_irq();

  ms = HAL_GetTick();
  us = TIM17->CNT;
  pending_after = TIM17->SR & TIM_SR_UIF;

  if (pending_after != 0U && us < 500U)
  {
    ms++;
  }

  uint32_t now_us = ms * 1000U + us;

  if ((int32_t)(now_us - last_us) < 0)
  {
    now_us = last_us;
  }

  last_us = now_us;

  __set_PRIMASK(primask);

  return now_us;
}



static void Metrics_Add(TaskMetrics_t *m, uint32_t value)
{
  if (m->count == 0U || value < m->min_ms)
  {
    m->min_ms = value;
  }

  if (m->count == 0U || value > m->max_ms)
  {
    m->max_ms = value;
  }

  m->sum_ms += value;
  m->count++;
}

static uint32_t Metrics_AbsDiff(uint32_t a, uint32_t b)
{
    return (a >= b) ? (a - b) : (b - a);
}

static void Metrics_CaptureSnapshot(void)
{
  if (metrics_snapshot.valid)
  {
    return;
  }

  metrics_snapshot.task_busy = task_busy;

  metrics_snapshot.button_late = button_late;
  metrics_snapshot.button_time_us = button_time_us;

  metrics_snapshot.adc_late = adc_late;
  metrics_snapshot.adc_time_us = adc_time_us;

  metrics_snapshot.mpu_time = mpu_time;
  metrics_snapshot.mpu_late = mpu_late;

  metrics_snapshot.report_time = report_time;
  metrics_snapshot.report_late = report_late;

  metrics_snapshot.button_missed = button_missed;
  metrics_snapshot.adc_missed = adc_missed;
  metrics_snapshot.mpu_missed = mpu_missed;
  metrics_snapshot.uart_missed = uart_missed;

  metrics_snapshot.button_jitter = button_jitter;
  metrics_snapshot.adc_jitter = adc_jitter;

  metrics_snapshot.cpu_count = uxTaskGetSystemState(
    metrics_snapshot.cpu_tasks,
    8U,
    &metrics_snapshot.cpu_total_us
  );

  Metrics_GetKernelStats(
    &metrics_snapshot.kernel_stats.count,
    &metrics_snapshot.kernel_stats.total_us,
    &metrics_snapshot.kernel_stats.max_us,
    &metrics_snapshot.kernel_stats.ticks
  );

    Metrics_GetSysTickStats(
    &metrics_snapshot.systick_stats.count,
    &metrics_snapshot.systick_stats.total_us,
    &metrics_snapshot.systick_stats.max_us
  );

  metrics_snapshot.captured_at_ms = HAL_GetTick();
  metrics_snapshot.valid = 1U;
}

static void Metrics_Print(const char *name, const TaskMetrics_t *m)
{
  if (m->count == 0U)
  {
    printf("%s: no samples\r\n", name);
    return;
  }

  printf(  "%s: n=%lu min=%lu avg=%lu max=%lu ms\r\n", name,
        (unsigned long)m->count,
        (unsigned long)m->min_ms,
        (unsigned long)(m->sum_ms / m->count),
        (unsigned long)m->max_ms
    );
}

static void Metrics_PrintUs(const char *name, const TaskMetrics_t *m)
{
  if (m->count == 0U)
  {
    printf("%s: no samples\r\n", name);
    return;
  }

  printf("%s: n=%lu min=%lu avg=%lu max=%lu us\r\n", name,
        (unsigned long)m->count,
        (unsigned long)m->min_ms,
        (unsigned long)(m->sum_ms / m->count),
        (unsigned long)m->max_ms);
}

static void Metrics_PrintBusy(const TaskBusy_t *b, uint32_t uptime_ms)
{
    uint64_t total_us =
        b->button_us +
        b->adc_us +
        b->mpu_us +
        b->report_us;

    printf("\r\n--- TASK OCCUPANCY ---\r\n");

    if (uptime_ms == 0U)
    {
        printf("No elapsed time\r\n");
        return;
    }

    uint64_t elapsed_us = (uint64_t)uptime_ms * 1000ULL;

    uint32_t total_pct = (uint32_t)((total_us * 10000ULL) / elapsed_us);

    uint32_t button_pct = (uint32_t)((b->button_us * 10000ULL) / elapsed_us);

    uint32_t adc_pct = (uint32_t)((b->adc_us * 10000ULL) / elapsed_us);

    uint32_t mpu_pct = (uint32_t)((b->mpu_us * 10000ULL) / elapsed_us);

    uint32_t report_pct = (uint32_t)((b->report_us * 10000ULL) / elapsed_us);

    printf("Measured task time: %lu ms\r\n",
           (unsigned long)(total_us / 1000ULL));

    printf("Measured task occupancy: %lu.%02lu %%\r\n",
           (unsigned long)(total_pct / 100U),
           (unsigned long)(total_pct % 100U));

    printf("Button: %lu ms | %lu.%02lu %%\r\n",
           (unsigned long)(b->button_us / 1000ULL),
           (unsigned long)(button_pct / 100U),
           (unsigned long)(button_pct % 100U));

    printf("ADC: %lu ms | %lu.%02lu %%\r\n",
           (unsigned long)(b->adc_us / 1000ULL),
           (unsigned long)(adc_pct / 100U),
           (unsigned long)(adc_pct % 100U));

    printf("MPU: %lu ms | %lu.%02lu %%\r\n",
           (unsigned long)(b->mpu_us / 1000ULL),
           (unsigned long)(mpu_pct / 100U),
           (unsigned long)(mpu_pct % 100U));

    printf("UART report: %lu ms | %lu.%02lu %%\r\n",
           (unsigned long)(b->report_us / 1000ULL),
           (unsigned long)(report_pct / 100U),
           (unsigned long)(report_pct % 100U));
}


static void Metrics_PrintCpuStats(uint8_t frozen)
{
  static TaskStatus_t live_tasks[8];

  const TaskStatus_t *tasks;
  UBaseType_t count;
  uint32_t total_us = 0U;

  if (frozen)
  {
    tasks = metrics_snapshot.cpu_tasks;
    count = metrics_snapshot.cpu_count;
    total_us = metrics_snapshot.cpu_total_us;
  }
  else
  {
    count = uxTaskGetSystemState(
      live_tasks,
      8U,
      &total_us
    );

    tasks = live_tasks;
  }

  printf("\r\n--- FREERTOS CPU USAGE ---\r\n");
  printf("CPU mode: %s\r\n", frozen ? "FROZEN" : "LIVE");

  if (count == 0U || total_us == 0U)
  {
    printf("Statistics unavailable\r\n");
    printf("-------------------------\r\n");
    return;
  }

  for (UBaseType_t i = 0U; i < count; i++)
  {
    uint32_t task_us = tasks[i].ulRunTimeCounter;

    uint32_t percent100 =
      (uint32_t)(((uint64_t)task_us * 10000ULL) / total_us);

    printf("%s: %lu ms | %lu.%02lu %%\r\n",
      tasks[i].pcTaskName,
      (unsigned long)(task_us / 1000U),
      (unsigned long)(percent100 / 100U),
      (unsigned long)(percent100 % 100U));
  }

  printf("Total elapsed: %lu ms\r\n",
    (unsigned long)(total_us / 1000U));

  printf("-------------------------\r\n");
}


static void Metrics_PrintKernelStats(uint8_t frozen)
{
  KernelStats_t stats = {0};

  if (frozen)
  {
    stats = metrics_snapshot.kernel_stats;
  }
  else
  {
    Metrics_GetKernelStats(
      &stats.count,
      &stats.total_us,
      &stats.max_us,
      &stats.ticks
    );
  }

  printf("\r\n--- FREERTOS KERNEL STATS ---\r\n");
  printf("Mode: %s\r\n", frozen ? "FROZEN" : "LIVE");

  printf("Scheduler selections: %lu\r\n",
    (unsigned long)stats.count);

  printf("SysTick hooks: %lu\r\n",
    (unsigned long)stats.ticks);

  if (stats.count > 0U)
  {
    uint32_t avg100 =
      (uint32_t)(((uint64_t)stats.total_us * 100ULL)
        / stats.count);

    printf("Scheduler selection avg: %lu.%02lu us\r\n",
      (unsigned long)(avg100 / 100U),
      (unsigned long)(avg100 % 100U));

    printf("Scheduler selection max: %lu us\r\n",
      (unsigned long)stats.max_us);
  }

  printf("Measured selection time: %lu us\r\n",
    (unsigned long)stats.total_us);

  printf("----------------------------\r\n");
}

static void Metrics_PrintSysTickStats(uint8_t frozen)
{
  SysTickStats_t stats = {0};

  if (frozen)
  {
    stats = metrics_snapshot.systick_stats;
  }
  else
  {
    Metrics_GetSysTickStats(
      &stats.count,
      &stats.total_us,
      &stats.max_us
    );
  }

  printf("\r\n--- SYSTICK ISR STATS ---\r\n");
  printf("Mode: %s\r\n", frozen ? "FROZEN" : "LIVE");
  printf("Calls: %lu\r\n", (unsigned long)stats.count);

  if (stats.count > 0U)
  {
    uint32_t avg100 =
      (uint32_t)(((uint64_t)stats.total_us * 100ULL) / stats.count);

    printf("Average: %lu.%02lu us\r\n",
      (unsigned long)(avg100 / 100U),
      (unsigned long)(avg100 % 100U));

    printf("Maximum: %lu us\r\n",
      (unsigned long)stats.max_us);
  }

  printf("Total: %lu us\r\n",
    (unsigned long)stats.total_us);

  printf("-------------------------\r\n");
}

static void Metrics_PrintReport(uint8_t use_snapshot)
{
  const MetricsSnapshot_t *s = &metrics_snapshot;

  if (use_snapshot && !s->valid)
  {
    printf("\r\n--- SNAPSHOT ---\r\n");
    printf("Snapshot pending: target=%lu ms, uptime=%lu ms\r\n",
          (unsigned long)METRICS_SNAPSHOT_MS,
          (unsigned long)HAL_GetTick());
    printf("--------------------\r\n");
    return;
    }

    uint8_t frozen = use_snapshot && s->valid;

    #define METRIC_VIEW(name) \
        (frozen ? &s->name : &name)

    uint32_t b_missed = frozen ? s->button_missed : button_missed;
    uint32_t a_missed = frozen ? s->adc_missed : adc_missed;
    uint32_t m_missed = frozen ? s->mpu_missed : mpu_missed;
    uint32_t u_missed = frozen ? s->uart_missed : uart_missed;

    uint32_t uptime_ms =
        frozen ? s->captured_at_ms : HAL_GetTick();

    printf("\r\n--- TASK METRICS ---\r\n");

    if (frozen)
    {
        printf("Metrics mode: FROZEN\r\n");
        printf("Target: %lu ms\r\n", (unsigned long)METRICS_SNAPSHOT_MS);
        printf("Captured at: %lu ms\r\n", (unsigned long)s->captured_at_ms);
        printf("Snapshot delay: %lu ms\r\n", (unsigned long)(s->captured_at_ms - METRICS_SNAPSHOT_MS));
    }
    else
    {
        printf("Metrics mode: LIVE\r\n");
    }

    Metrics_Print("Button lateness", METRIC_VIEW(button_late));

    Metrics_Print("ADC lateness", METRIC_VIEW(adc_late));

    Metrics_Print("MPU time", METRIC_VIEW(mpu_time));
    Metrics_Print("MPU lateness", METRIC_VIEW(mpu_late));

    Metrics_Print("UART report time", METRIC_VIEW(report_time));
    Metrics_Print("UART report lateness", METRIC_VIEW(report_late));

    Metrics_PrintUs("Button time", METRIC_VIEW(button_time_us));
    Metrics_PrintUs("ADC time", METRIC_VIEW(adc_time_us));

    Metrics_Print("Button jitter", METRIC_VIEW(button_jitter));
    Metrics_Print("ADC jitter", METRIC_VIEW(adc_jitter));

    #undef METRIC_VIEW

    printf(
        "Missed periods | Button=%lu ADC=%lu MPU=%lu UART=%lu\r\n",
        (unsigned long)b_missed,
        (unsigned long)a_missed,
        (unsigned long)m_missed,
        (unsigned long)u_missed
    );

    printf("Uptime: %lu ms\r\n", (unsigned long)uptime_ms);

    if (uptime_ms > 0U)
    {
        uint32_t b_rate = (uint32_t)(((uint64_t)b_missed * 100000ULL) / uptime_ms);

        uint32_t a_rate = (uint32_t)(((uint64_t)a_missed * 100000ULL) / uptime_ms);

        uint32_t m_rate = (uint32_t)(((uint64_t)m_missed * 100000ULL) / uptime_ms);

        uint32_t u_rate = (uint32_t)(((uint64_t)u_missed * 100000ULL) / uptime_ms);

        printf(
            "Missed/s | Button=%lu.%02lu ADC=%lu.%02lu "
            "MPU=%lu.%02lu UART=%lu.%02lu\r\n",
            (unsigned long)(b_rate / 100U),
            (unsigned long)(b_rate % 100U),
            (unsigned long)(a_rate / 100U),
            (unsigned long)(a_rate % 100U),
            (unsigned long)(m_rate / 100U),
            (unsigned long)(m_rate % 100U),
            (unsigned long)(u_rate / 100U),
            (unsigned long)(u_rate % 100U)
        );
    }

    const TaskBusy_t *busy_view = frozen ? &s->task_busy : &task_busy;

    Metrics_PrintBusy(busy_view, uptime_ms);

    printf("--------------------\r\n");

  Metrics_PrintCpuStats(frozen);
  Metrics_PrintKernelStats(frozen);
  Metrics_PrintSysTickStats(frozen);
}

static void Uart_ProcessCommand(const char *command)
{
  if (strcmp(command, "HELP") == 0)
  {
    printf("Commands: HELP, STAT, LOG, METR, SNAP, ALL, STACK\r\n");
  }
  else if (strcmp(command, "ALL") == 0)
  {
    printf("\r\n========== FULL REPORT ==========\r\n");

    Uart_ProcessCommand("SNAP");
    Uart_ProcessCommand("STAT");
    Uart_ProcessCommand("LOG");
    Uart_ProcessCommand("STACK");

    printf("========== END REPORT ==========\r\n");
  }
  else if (strcmp(command, "STAT") == 0)
  {
    printf(
      "STATUS | System=%s | Shock=%lu | Tilt=%lu | Stored=%u\r\n",
      system_state == SYSTEM_ARMED ? "ARMED" : "DISARMED",
      (unsigned long)shock_count,
      (unsigned long)tilt_count,
      (unsigned int)event_log_count);
  }
  else if (strcmp(command, "LOG") == 0)
  {
      EventLog_Print();
  }
  else if (strcmp(command, "METR") == 0)
  {
    Metrics_PrintReport(0U);
  }
  else if (strcmp(command, "SNAP") == 0)
  {
    Metrics_PrintReport(1U);
  }
  else if (strcmp(command, "STACK") == 0)
  {
    StackPaint_Print();
  }
  else
  {
    printf("Unknown command [%s]. Type HELP\r\n", command);
  }
}

static void uart_task(void)
{
  uint8_t byte;
  uint8_t processed = 0;

  while (processed < 8U && HAL_UART_Receive(&huart2, &byte, 1, 0) == HAL_OK)
  {
    processed++;

    if (byte == '\r' || byte == '\n')
    {
      if (uart_cmd_overflow)
      {
        printf("UART ERROR: command too long\r\n");
      }
      else if (uart_cmd_length > 0U)
      {
        uart_cmd_buffer[uart_cmd_length] = '\0';
        
        xSemaphoreTakeRecursive(uart_mutex, portMAX_DELAY);
        Uart_ProcessCommand(uart_cmd_buffer);
        xSemaphoreGiveRecursive(uart_mutex);
      
      }

      uart_cmd_length = 0U;
      uart_cmd_overflow = 0U;
    }
    else if (!uart_cmd_overflow)
    {
      if (uart_cmd_length < UART_CMD_BUFFER_SIZE - 1U)
      {
        uart_cmd_buffer[uart_cmd_length++] = (char)byte;
      }
      else
      {
        uart_cmd_overflow = 1U;
      }
    }
  }
}

/* print curr sys measurements */
static void uart_report_task(void)
{
  
  printf("System: %s\r\n",system_state == SYSTEM_ARMED ? "ARMED" : "DISARMED");
  printf("Shock threshold=%lu mg | Shock count=%lu\r\n",(unsigned long)shock_threshold_mg,(unsigned long)shock_count);
  printf("Tilt count=%lu\r\n",(unsigned long)tilt_count);

  printf(
      "Stored events=%u | Total events=%lu\r\n",
      (unsigned int)event_log_count,
      (unsigned long)event_total_count
  );

  printf(
      "ADC=%lu | Button=%s | LED=%s\r\n",
      (unsigned long)adc_value,
      button_state == GPIO_PIN_RESET ? "PRESSED" : "RELEASED",
      HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5) == GPIO_PIN_SET ? "ON" : "OFF");

  if (!mpu_data_valid)
  {
    printf("MPU6050 unavailable or read error\r\n");
    return;
  }

  printf(
      "Accel: X=%d Y=%d Z=%d\r\n",
      (int)mpu_data.accel.x,
      (int)mpu_data.accel.y,
      (int)mpu_data.accel.z);

  printf("Accel_G: X=");
  PrintAccelG(mpu_data.accel.x);
  printf(" Y=");
  PrintAccelG(mpu_data.accel.y);
  printf(" Z=");
  PrintAccelG(mpu_data.accel.z);
  printf("\r\n");

  printf(
    "Gyro raw: X=%d Y=%d Z=%d\r\n",
    (int)mpu_data.gyro.x,
    (int)mpu_data.gyro.y,
    (int)mpu_data.gyro.z
  );

  printf("Gyro dps: X=");
  PrintGyroDps(mpu_data.gyro.x);
  printf(" Y=");
  PrintGyroDps(mpu_data.gyro.y);
  printf(" Z=");
  PrintGyroDps(mpu_data.gyro.z);
  printf("\r\n");

  printf(
    "Temperature raw: %d\r\n",
    (int)mpu_data.temperature
  );

  printf("Temperature C: ");
  PrintTemperatureC(mpu_data.temperature);
  printf("\r\n\r\n");
}

static void StackPaint_Init(void)
{
    uintptr_t bottom = (uintptr_t)&_sstack;
    uintptr_t top = (uintptr_t)&_estack;
    uintptr_t sp = (uintptr_t)__get_MSP();

    /* Do not overwrite the active stack */
    if (sp > top || sp <= bottom + STACK_GUARD_BYTES)
    {
        return;
    }

    uintptr_t safe_top =
        (sp - STACK_GUARD_BYTES) & ~(uintptr_t)3U;

    if (safe_top <= bottom)
    {
        return;
    }

    for (uintptr_t addr = bottom;
         addr < safe_top;
         addr += sizeof(uint32_t))
    {
        *(volatile uint32_t *)addr = STACK_PAINT_PATTERN;
    }

    stack_paint_top = safe_top;
    stack_paint_ready = 1U;
}

static void StackPaint_Print(void)
{
  if (!stack_paint_ready)
  {
    printf("STACK: painting unavailable\r\n");
    return;
  }

  uintptr_t bottom = (uintptr_t)&_sstack;
  uintptr_t top = (uintptr_t)&_estack;
  uintptr_t first_changed = stack_paint_top;

  for (uintptr_t addr = bottom; addr < stack_paint_top; addr += sizeof(uint32_t))
  {
    if (*(volatile uint32_t *)addr != STACK_PAINT_PATTERN)
    {
      first_changed = addr;
      break;
    }
  }

  uint32_t reserved = (uint32_t)(top - bottom);
  uint32_t monitored = (uint32_t)(stack_paint_top - bottom);

  printf("\r\n--- STACK PAINTING ---\r\n");
  printf("Reserved stack: %lu bytes\r\n", (unsigned long)reserved);

  printf("Painted region: %lu bytes\r\n", (unsigned long)monitored);

  if (first_changed == stack_paint_top)
  {
    printf("Painted region untouched\r\n");
    printf("No measurable stack high-water mark in painted region\r\n");
  }
  else
  {
    uint32_t reached_depth =
    (uint32_t)(top - first_changed);

    printf("Deepest modified stack depth: %lu bytes\r\n", (unsigned long)reached_depth);

    if (first_changed == bottom)
    {
      printf("WARNING: stack reached monitored lower boundary\r\n");
    }
  }

  printf("--------------------\r\n");
}


#if LAB4_ISR_LATENCY_TEST

static TaskHandle_t lab4_button_target = NULL;
static volatile uint16_t lab4_isr_timestamp = 0U;

static uint32_t lab4_latency_min = UINT32_MAX;
static uint32_t lab4_latency_max = 0U;
static uint32_t lab4_latency_total = 0U;
static uint32_t lab4_latency_count = 0U;
static uint32_t lab4_notifications_lost = 0U;
static uint8_t lab4_latency_reported = 0U;

void Lab4_NotifyButtonFromISR(void)
{
  if (lab4_button_target == NULL)
  {
    return;
  }

  BaseType_t higher_priority_woken = pdFALSE;

  lab4_isr_timestamp = (uint16_t)TIM16->CNT;

  vTaskNotifyGiveFromISR(
    lab4_button_target,
    &higher_priority_woken
  );

  portYIELD_FROM_ISR(higher_priority_woken);
}

static void Lab4_RecordLatency(uint32_t notifications)
{
  uint16_t now = (uint16_t)TIM16->CNT;
  uint32_t elapsed_us =
    (uint16_t)(now - lab4_isr_timestamp);

  if (notifications > 1U)
  {
    lab4_notifications_lost += notifications - 1U;
  }

  if (elapsed_us < lab4_latency_min)
  {
    lab4_latency_min = elapsed_us;
  }

  if (elapsed_us > lab4_latency_max)
  {
    lab4_latency_max = elapsed_us;
  }

  lab4_latency_total += elapsed_us;
  lab4_latency_count++;
}

static void Lab4_PrintLatencyOnce(void)
{
  if (lab4_latency_reported != 0U ||
      HAL_GetTick() < 60000U ||
      lab4_latency_count == 0U)
  {
    return;
  }

  lab4_latency_reported = 1U;

  printf(
    "\r\n--- ISR TO TASK LATENCY ---\r\n"
    "Samples: %lu\r\n"
    "Minimum: %lu us\r\n"
    "Average: %lu us\r\n"
    "Maximum: %lu us\r\n"
    "Coalesced notifications: %lu\r\n"
    "---------------------------\r\n",
    (unsigned long)lab4_latency_count,
    (unsigned long)lab4_latency_min,
    (unsigned long)(
      lab4_latency_total / lab4_latency_count
    ),
    (unsigned long)lab4_latency_max,
    (unsigned long)lab4_notifications_lost
  );
}

#endif


#if LAB4_PRIORITY_INVERSION_TEST

static SemaphoreHandle_t lab4_resource = NULL;
static TaskHandle_t lab4_high_handle = NULL;
static TaskHandle_t lab4_medium_handle = NULL;

static volatile uint32_t lab4_high_wait_us = 0U;
static volatile uint32_t lab4_low_hold_us = 0U;
static volatile uint32_t lab4_medium_busy_us = 0U;

static void Lab4_BusyWaitUs(uint16_t duration_us)
{
  uint16_t start = (uint16_t)TIM16->CNT;

  while ((uint16_t)((uint16_t)TIM16->CNT - start) < duration_us)
  {
    __NOP();
  }
}

static void Lab4_HighTask(void)
{
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

  uint16_t start = (uint16_t)TIM16->CNT;

  if (xSemaphoreTake(lab4_resource, portMAX_DELAY) != pdTRUE)
  {
    Error_Handler();
  }

  lab4_high_wait_us =
    (uint16_t)((uint16_t)TIM16->CNT - start);

  xSemaphoreGive(lab4_resource);

  vTaskDelay(pdMS_TO_TICKS(100));

  printf(
    "\r\n--- PRIORITY INVERSION TEST ---\r\n"
    "Mode: %s\r\n"
    "High wait: %lu us\r\n"
    "Low resource hold: %lu us\r\n"
    "Medium CPU work: %lu us\r\n"
    "-------------------------------\r\n",
#if LAB4_USE_MUTEX
    "MUTEX",
#else
    "BINARY SEMAPHORE",
#endif
    (unsigned long)lab4_high_wait_us,
    (unsigned long)lab4_low_hold_us,
    (unsigned long)lab4_medium_busy_us
  );

  for (;;)
  {
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

static void Lab4_MediumTask(void)
{
  ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

  uint16_t start = (uint16_t)TIM16->CNT;

  Lab4_BusyWaitUs(30000U);

  lab4_medium_busy_us =
    (uint16_t)((uint16_t)TIM16->CNT - start);

  for (;;)
  {
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

static void Lab4_LowTask(void)
{
  if (xSemaphoreTake(lab4_resource, portMAX_DELAY) != pdTRUE)
  {
    Error_Handler();
  }

  uint16_t start = (uint16_t)TIM16->CNT;

  /*
   * High wakes, attempts to take resource and blocks.
   * Medium then becomes ready.
   */
  xTaskNotifyGive(lab4_high_handle);
  xTaskNotifyGive(lab4_medium_handle);

  Lab4_BusyWaitUs(5000U);

  lab4_low_hold_us =
    (uint16_t)((uint16_t)TIM16->CNT - start);

  xSemaphoreGive(lab4_resource);

  for (;;)
  {
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

#endif

#if LAB4_STACK_OVERFLOW_TEST

static volatile uint32_t lab4_stack_test_started = 0U;

static void Lab4_StackOverflowTest(void)
{
  TaskStatus_t task_info;

  vTaskGetInfo(
    NULL,
    &task_info,
    pdFALSE,
    eRunning
  );

  if (task_info.pxStackBase == NULL)
  {
    Error_Handler();
  }

  volatile uint32_t *guard =
    (volatile uint32_t *)task_info.pxStackBase;

  lab4_stack_test_started = 1U;
  guard[0] = 0xDEADBEEFU;

  taskYIELD();

  for (;;)
  {
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

#endif

#if LAB4_STARVATION_TEST

static volatile uint32_t lab4_low_runs = 0U;
static volatile uint32_t lab4_busy_counter = 0U;

static void Lab4_StarvationHighTask(void)
{
  uint32_t initial_count;
  uint32_t baseline_count;
  uint32_t starvation_count;
  uint32_t recovery_count;
  uint32_t start_ms;

  /*
   * Phase 1: let the low-priority task execute
   */
  initial_count = lab4_low_runs;

  vTaskDelay(pdMS_TO_TICKS(200));

  baseline_count = lab4_low_runs - initial_count;

  /*
   * Phase 2: keep the high-priority task Ready
   */
  start_ms = HAL_GetTick();

  while ((uint32_t)(HAL_GetTick() - start_ms) < 300U)
  {
    lab4_busy_counter++;
  }

  starvation_count = lab4_low_runs - initial_count - baseline_count;

  /*
   * Phase 3: block the high-priority task and let the low-priority task recover
   */
  initial_count = lab4_low_runs;

  vTaskDelay(pdMS_TO_TICKS(200));

  recovery_count = lab4_low_runs - initial_count;

  printf(
    "\r\n--- STARVATION TEST ---\r\n"
    "High priority: 4\r\n"
    "Low priority: 2\r\n"
    "Baseline low runs (200 ms): %lu\r\n"
    "Starvation low runs (300 ms): %lu\r\n"
    "Recovery low runs (200 ms): %lu\r\n"
    "High busy iterations: %lu\r\n"
    "-----------------------\r\n",
    (unsigned long)baseline_count,
    (unsigned long)starvation_count,
    (unsigned long)recovery_count,
    (unsigned long)lab4_busy_counter
  );

  for (;;)
  {
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

static void Lab4_StarvationLowTask(void)
{
  for (;;)
  {
    lab4_low_runs++;
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

#endif

#if LAB4_QUEUE_EXHAUSTION_TEST

#define LAB4_QUEUE_LENGTH  3U
#define LAB4_QUEUE_SENDS   10U

static QueueHandle_t lab4_test_queue = NULL;

static volatile uint32_t lab4_queue_sent = 0U;
static volatile uint32_t lab4_queue_full = 0U;
static volatile uint32_t lab4_queue_received = 0U;
static volatile uint32_t lab4_queue_last_value = 0U;

static void Lab4_QueueProducer(void)
{
  uint32_t item;

  for (item = 1U; item <= LAB4_QUEUE_SENDS; item++)
  {
    BaseType_t result = xQueueSend(
      lab4_test_queue,
      &item,
      0
    );

    if (result == pdPASS)
    {
      lab4_queue_sent++;
    }
    else
    {
      lab4_queue_full++;
    }
  }

  vTaskDelay(pdMS_TO_TICKS(200));

  printf(
    "\r\n--- QUEUE EXHAUSTION TEST ---\r\n"
    "Queue capacity: %lu\r\n"
    "Send attempts: %lu\r\n"
    "Successful sends: %lu\r\n"
    "Failed sends (full): %lu\r\n"
    "Received items: %lu\r\n"
    "Last received value: %lu\r\n"
    "Items remaining: %lu\r\n"
    "Free heap: %lu bytes\r\n"
    "-----------------------------\r\n",
    (unsigned long)LAB4_QUEUE_LENGTH,
    (unsigned long)LAB4_QUEUE_SENDS,
    (unsigned long)lab4_queue_sent,
    (unsigned long)lab4_queue_full,
    (unsigned long)lab4_queue_received,
    (unsigned long)lab4_queue_last_value,
    (unsigned long)uxQueueMessagesWaiting(lab4_test_queue),
    (unsigned long)xPortGetFreeHeapSize()
  );

  for (;;)
  {
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

static void Lab4_QueueConsumer(void)
{
  uint32_t item;

  while (xQueueReceive(
    lab4_test_queue,
    &item,
    0
  ) == pdPASS)
  {
    lab4_queue_received++;
    lab4_queue_last_value = item;
  }

  for (;;)
  {
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

#endif

#if LAB4_HEAP_EXHAUSTION_TEST

#define LAB4_HEAP_BLOCK_SIZE 32U

static volatile uint32_t lab4_heap_allocations = 0U;
static volatile uint32_t lab4_heap_allocated_bytes = 0U;

static void Lab4_HeapExhaustionTest(void)
{
  printf(
    "\r\n--- HEAP EXHAUSTION TEST ---\r\n"
    "Allocator: heap_4\r\n"
    "Total heap: %lu bytes\r\n"
    "Block size: %lu bytes\r\n"
    "Initial free heap: %lu bytes\r\n"
    "Initial minimum free heap: %lu bytes\r\n",
    (unsigned long)configTOTAL_HEAP_SIZE,
    (unsigned long)LAB4_HEAP_BLOCK_SIZE,
    (unsigned long)xPortGetFreeHeapSize(),
    (unsigned long)xPortGetMinimumEverFreeHeapSize()
  );

  for (;;)
  {
    size_t free_before = xPortGetFreeHeapSize();

    printf(
      "Allocation #%lu: request=%lu, free_before=%lu\r\n",
      (unsigned long)(lab4_heap_allocations + 1U),
      (unsigned long)LAB4_HEAP_BLOCK_SIZE,
      (unsigned long)free_before
    );

    void *block = pvPortMalloc(LAB4_HEAP_BLOCK_SIZE);

    if (block == NULL)
    {
      printf("ERROR: allocation returned NULL\r\n");

      for (;;)
      {
        __NOP();
      }
    }

    lab4_heap_allocations++;
    lab4_heap_allocated_bytes += LAB4_HEAP_BLOCK_SIZE;

    printf(
      "Success: allocations=%lu, payload=%lu, free=%lu\r\n",
      (unsigned long)lab4_heap_allocations,
      (unsigned long)lab4_heap_allocated_bytes,
      (unsigned long)xPortGetFreeHeapSize()
    );
  }
}

#endif


/* FreeRTOS Button task */
static void RtosButtonTask(void *argument)
{
  (void)argument;

  #if LAB4_HEAP_EXHAUSTION_TEST
    Lab4_HeapExhaustionTest();
    return;
  #endif

  #if LAB4_QUEUE_EXHAUSTION_TEST
    Lab4_QueueProducer();
    return;
  #endif

  #if LAB4_STARVATION_TEST
    Lab4_StarvationHighTask();
    return;
  #endif

  #if LAB4_STACK_OVERFLOW_TEST
    Lab4_StackOverflowTest();
    return;
  #endif

  #if LAB4_PRIORITY_INVERSION_TEST
    Lab4_HighTask();
    return;
  #endif

  #if LAB4_ISR_LATENCY_TEST
    
  #endif

  TickType_t last_wake = xTaskGetTickCount();
  TickType_t expected_wake = last_wake;
  TickType_t previous_wake = 0;

  printf("FreeRTOS Button task started\r\n");
  
  for (;;)
  {
    TickType_t actual_wake = xTaskGetTickCount();
    uint32_t lateness_ms = (uint32_t)(actual_wake - expected_wake) * portTICK_PERIOD_MS;
    if (previous_wake != 0U)
    {
      uint32_t actual_period_ticks = (uint32_t)(actual_wake - previous_wake);
      uint32_t actual_period_ms = actual_period_ticks * portTICK_PERIOD_MS;
      uint32_t jitter_ms = Metrics_AbsDiff(actual_period_ms, BUTTON_PERIOD_MS);

      Metrics_Add(&button_jitter, jitter_ms);
    }

previous_wake = actual_wake;

    Metrics_Add(&button_late, lateness_ms);

    if (lateness_ms >= BUTTON_PERIOD_MS)
    {
      button_missed++;
    }

    uint16_t start_us = (uint16_t)TIM16->CNT;

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_SET);

    button_task();

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_RESET);

    led_task();

    uint32_t elapsed_us = (uint16_t)((uint16_t)TIM16->CNT - start_us);

    Metrics_Add(&button_time_us, elapsed_us);
    task_busy.button_us += elapsed_us;

    if (!metrics_snapshot.valid && HAL_GetTick() >= METRICS_SNAPSHOT_MS)
    {
      Metrics_CaptureSnapshot();
    }

    expected_wake += pdMS_TO_TICKS(BUTTON_PERIOD_MS);

    #if LAB4_ISR_LATENCY_TEST
      uint32_t notifications = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    if (notifications != 0U)
    {
      Lab4_RecordLatency(notifications);
      Lab4_PrintLatencyOnce();
    }
    #else
      vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(BUTTON_PERIOD_MS));
    #endif
  }
}

/* FreeRTOS ADC task */
static void RtosAdcTask(void *argument)
{
  (void)argument;

  #if LAB4_PRIORITY_INVERSION_TEST
    Lab4_MediumTask();
    return;
  #endif

  TickType_t last_wake = xTaskGetTickCount();
  TickType_t expected_wake = last_wake;
  TickType_t previous_wake = 0;

  for (;;)
  {
    TickType_t actual_wake = xTaskGetTickCount();
    uint32_t lateness_ms = (uint32_t)(actual_wake - expected_wake) * portTICK_PERIOD_MS;

    if (previous_wake != 0U)
    {
      uint32_t actual_period_ticks = (uint32_t)(actual_wake - previous_wake);
      uint32_t actual_period_ms = actual_period_ticks * portTICK_PERIOD_MS;
      uint32_t jitter_ms = Metrics_AbsDiff(actual_period_ms, ADC_PERIOD_MS);

      Metrics_Add(&adc_jitter, jitter_ms);
    }
    
    previous_wake = actual_wake;

    Metrics_Add(&adc_late, lateness_ms);

    if (lateness_ms >= ADC_PERIOD_MS)
    {
      adc_missed++;
    }

    uint16_t start_us = (uint16_t)TIM16->CNT;
    
    adc_task();

    uint32_t elapsed_us = (uint16_t)((uint16_t)TIM16->CNT - start_us);

    Metrics_Add(&adc_time_us, elapsed_us);
    task_busy.adc_us += elapsed_us;
    
    expected_wake += pdMS_TO_TICKS(ADC_PERIOD_MS);
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(ADC_PERIOD_MS));
  }
}

/* FreeRTOS MPU task */
static void RtosMpuTask(void *argument)
{
  (void)argument;

  #if LAB4_QUEUE_EXHAUSTION_TEST
    Lab4_QueueConsumer();
    return;
  #endif

  #if LAB4_STARVATION_TEST
    Lab4_StarvationLowTask();
    return;
  #endif

  #if LAB4_PRIORITY_INVERSION_TEST
    Lab4_LowTask();
    return;
  #endif

  TickType_t last_wake = xTaskGetTickCount();
  TickType_t expected_wake = last_wake;

  for (;;)
  {
    TickType_t actual_wake = xTaskGetTickCount();
    uint32_t lateness_ms = (uint32_t)(actual_wake - expected_wake) * portTICK_PERIOD_MS;

    Metrics_Add(&mpu_late, lateness_ms);

    if (lateness_ms >= MPU_PERIOD_MS)
    {
      mpu_missed++;
    }

    uint32_t start_us = Metrics_Micros();

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_SET);

    mpu_task();

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET);

    uint32_t elapsed_us = Metrics_Micros() - start_us;

    Metrics_Add(&mpu_time, elapsed_us / 1000U);
    task_busy.mpu_us += elapsed_us;

    expected_wake += pdMS_TO_TICKS(MPU_PERIOD_MS);
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(MPU_PERIOD_MS));
  }
}


/* FreeRTOS UART CLI task */
static void RtosUartTask(void *argument)
{
  (void)argument;

  TickType_t last_wake = xTaskGetTickCount();

  for (;;)
  {
    uart_task();

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));
  }
}


/* FreeRTOS periodic UART report task */
static void RtosReportTask(void *argument)
{
  (void)argument;

  TickType_t last_wake = xTaskGetTickCount();
  TickType_t expected_wake = last_wake;

  for (;;)
  {
    expected_wake += pdMS_TO_TICKS(UART_PERIOD_MS);
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(UART_PERIOD_MS));

    TickType_t actual_wake = xTaskGetTickCount();
    uint32_t lateness_ms = (uint32_t)(actual_wake - expected_wake) * portTICK_PERIOD_MS;

    Metrics_Add(&report_late, lateness_ms);

    if (lateness_ms >= UART_PERIOD_MS)
    {
      uart_missed++;
    }

    xSemaphoreTakeRecursive(uart_mutex, portMAX_DELAY);

    uint32_t start_us = Metrics_Micros();
    
    uart_report_task();

    uint32_t elapsed_us = Metrics_Micros() - start_us;

    Metrics_Add(&report_time, elapsed_us / 1000U);
    task_busy.report_us += elapsed_us;

    printf("--- FreeRTOS MEMORY ---\r\n");
    printf("Free heap: %lu bytes\r\n", (unsigned long)xPortGetFreeHeapSize());
    printf("Minimum free heap: %lu bytes\r\n", (unsigned long)xPortGetMinimumEverFreeHeapSize());
    printf("Report stack free: %lu bytes\r\n", (unsigned long)(uxTaskGetStackHighWaterMark(NULL) * sizeof(StackType_t)));
    printf("Button stack free: %lu bytes\r\n", (unsigned long)(uxTaskGetStackHighWaterMark(button_handle) * sizeof(StackType_t)));
    printf("ADC stack free: %lu bytes\r\n", (unsigned long)(uxTaskGetStackHighWaterMark(adc_handle) * sizeof(StackType_t)));
    printf("MPU stack free: %lu bytes\r\n", (unsigned long)(uxTaskGetStackHighWaterMark(mpu_handle) * sizeof(StackType_t)));
    printf("UART stack free: %lu bytes\r\n", (unsigned long)(uxTaskGetStackHighWaterMark(uart_handle) * sizeof(StackType_t)));
    printf("----------------------\r\n");

    xSemaphoreGiveRecursive(uart_mutex);
  }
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

  __HAL_RCC_TIM16_CLK_ENABLE();

  TIM16->CR1 = 0U;
  TIM16->PSC = (HAL_RCC_GetPCLK1Freq() / 1000000U) - 1U;
  TIM16->ARR = 0xFFFFU;
  TIM16->CNT = 0U;
  TIM16->EGR = TIM_EGR_UG;
  TIM16->SR = 0U;
  TIM16->DIER = TIM_DIER_UIE;

  HAL_NVIC_SetPriority(TIM16_IRQn, 0U, 0U);
  HAL_NVIC_ClearPendingIRQ(TIM16_IRQn);
  HAL_NVIC_EnableIRQ(TIM16_IRQn);

  TIM16->CR1 = TIM_CR1_CEN;

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  // MX_I2C1_Init(); //changed to SoftI2C
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  /* logic analyzer:
     PA6 - D3 MPU 
     PA7 - D4 button
  */
  GPIO_InitTypeDef GPIO_Probe = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();

  GPIO_Probe.Pin = GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8;
  GPIO_Probe.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_Probe.Pull = GPIO_NOPULL;
  GPIO_Probe.Speed = GPIO_SPEED_FREQ_HIGH;

  HAL_GPIO_Init(GPIOA, &GPIO_Probe);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8, GPIO_PIN_RESET);

  // Nucleo started!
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

  /* Initialize stack high-water measurement */
  StackPaint_Init();

  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED_GREEN);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  // BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

/* temporary FreeRTOS startup test */
  BaseType_t task_created;

  uart_mutex = xSemaphoreCreateRecursiveMutex();

  if (uart_mutex == NULL)
  {
    Error_Handler();
  }


  #if LAB4_PRIORITY_INVERSION_TEST

  #if LAB4_USE_MUTEX
    lab4_resource = xSemaphoreCreateMutex();
  #else
    lab4_resource = xSemaphoreCreateBinary();
  #endif

    if (lab4_resource == NULL)
    {
      Error_Handler();
    }

  #if !LAB4_USE_MUTEX
    xSemaphoreGive(lab4_resource);
  #endif

  #endif

  
  #if LAB4_QUEUE_EXHAUSTION_TEST

    lab4_test_queue = xQueueCreate(
      LAB4_QUEUE_LENGTH,
      sizeof(uint32_t)
    );

    if (lab4_test_queue == NULL)
    {
      printf("LAB4 ERROR: queue allocation failed\r\n");
      Error_Handler();
    }

  #endif


  task_created = xTaskCreate(
    RtosButtonTask, "Button", 192, NULL, 4, &button_handle
  );
  if(task_created != pdPASS)
  {
    Error_Handler();
  }

  #if LAB4_PRIORITY_INVERSION_TEST
    lab4_high_handle = button_handle;
  #endif

  task_created = xTaskCreate(
    RtosAdcTask, "ADC", 112, NULL, 3, &adc_handle
  );
  if(task_created != pdPASS)
  {
    Error_Handler();
  }

  #if LAB4_PRIORITY_INVERSION_TEST
    lab4_medium_handle = adc_handle;
  #endif

  task_created = xTaskCreate(
    RtosMpuTask, "MPU", 224, NULL, 2, &mpu_handle
  );
  if(task_created != pdPASS)
  {
    Error_Handler();
  }

  task_created = xTaskCreate(
    RtosUartTask, "UART", 256, NULL, 1, &uart_handle
  );
  if(task_created != pdPASS)
  {
    Error_Handler();
  }

  task_created = xTaskCreate(
    RtosReportTask, "Report", 320, NULL, 1, &report_handle
  );
  if(task_created != pdPASS)
  {
    Error_Handler();
  }

  vTaskStartScheduler();

  Error_Handler();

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
