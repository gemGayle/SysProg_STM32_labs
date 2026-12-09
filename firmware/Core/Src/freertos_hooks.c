
#include "FreeRTOS.h"
#include "task.h"
#include "stm32c0xx_hal.h"
#include "FreeRTOSConfig.h"

static volatile uint32_t metrics_tick_count = 0U;
void vApplicationTickHook(void)
{
    metrics_tick_count++;
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
  (void)task;
  (void)name;

  taskDISABLE_INTERRUPTS();

  #if LAB4_STACK_OVERFLOW_TEST
    GPIOA->BSRR = GPIO_PIN_8;
  #endif

  for (;;)
  {
    __NOP();
  }
}


void vApplicationMallocFailedHook(void)
{
  taskDISABLE_INTERRUPTS();

  #if LAB4_HEAP_EXHAUSTION_TEST
    GPIOA->BSRR = GPIO_PIN_8;
  #endif

  for (;;)
  {
    __NOP();
  }
}


/* TIM16: 1 MHz, 16-bit counter extended to 32 bits. */
static volatile uint32_t tim16_high_us = 0U;

void TIM16_IRQHandler(void)
{
  if ((TIM16->SR & TIM_SR_UIF) != 0U)
  {
    TIM16->SR = (uint32_t)~TIM_SR_UIF;
    tim16_high_us += 65536U;
  }
}

uint32_t Metrics_RunTimeCounter(void)
{
  uint32_t primask = __get_PRIMASK();
  uint32_t high;
  uint32_t pending_before;
  uint32_t pending_after;
  uint16_t count;

  __disable_irq();

  high = tim16_high_us;

  do
  {
    pending_before = TIM16->SR & TIM_SR_UIF;
    count = (uint16_t)TIM16->CNT;
    pending_after = TIM16->SR & TIM_SR_UIF;
  }
  while (pending_before != pending_after);

  if (pending_after != 0U)
  {
    high += 65536U;
  }

  __set_PRIMASK(primask);

  return high + count;
}

/* Scheduler-selection instrumentation. */
static uint16_t switch_start_us = 0U;
static uint32_t switch_total_us = 0U;
static uint32_t switch_max_us = 0U;
static uint32_t switch_count = 0U;
static uint8_t switch_measure_active = 0U;


void Metrics_SwitchOut(void)
{
  switch_start_us = (uint16_t)TIM16->CNT;
  switch_measure_active = 1U;
}

void Metrics_SwitchIn(void)
{
  if (switch_measure_active == 0U)
  {
    return;
  }

  uint16_t now = (uint16_t)TIM16->CNT;
  uint32_t elapsed_us =
    (uint16_t)(now - switch_start_us);

  switch_measure_active = 0U;
  switch_count++;
  switch_total_us += elapsed_us;

  if (elapsed_us > switch_max_us)
  {
    switch_max_us = elapsed_us;
  }
}

void Metrics_GetKernelStats(
  uint32_t *count,
  uint32_t *total_us,
  uint32_t *max_us,
  uint32_t *ticks)
{
  uint32_t primask = __get_PRIMASK();

  __disable_irq();

  *count = switch_count;
  *total_us = switch_total_us;
  *max_us = switch_max_us;
  *ticks = metrics_tick_count;

  __set_PRIMASK(primask);
}

/* SysTick ISR timing: TIM16 runs at 1 MHz. */
static uint16_t systick_start_us = 0U;
static volatile uint32_t systick_total_us = 0U;
static volatile uint32_t systick_max_us = 0U;
static volatile uint32_t systick_count = 0U;


void Metrics_SysTickEnter(void)
{
  systick_start_us = (uint16_t)TIM16->CNT;
}

void Metrics_SysTickExit(void)
{
  uint16_t now = (uint16_t)TIM16->CNT;
  uint32_t elapsed_us =
    (uint16_t)(now - systick_start_us);

  systick_total_us += elapsed_us;
  systick_count++;

  if (elapsed_us > systick_max_us)
  {
    systick_max_us = elapsed_us;
  }
}

void Metrics_GetSysTickStats(
  uint32_t *count,
  uint32_t *total_us,
  uint32_t *max_us)
{
  uint32_t primask = __get_PRIMASK();

  __disable_irq();

  *count = systick_count;
  *total_us = systick_total_us;
  *max_us = systick_max_us;

  __set_PRIMASK(primask);
}