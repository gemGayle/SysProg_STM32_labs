
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#include "stm32c0xx.h"

/* Scheduler */
#define configUSE_PREEMPTION                    1
#define configUSE_TIME_SLICING                  1
#define configCPU_CLOCK_HZ                      ( SystemCoreClock )
#define configTICK_RATE_HZ                      1000
#define configMAX_PRIORITIES                    5
#define configMINIMAL_STACK_SIZE                128
#define configMAX_TASK_NAME_LEN                 12
#define configUSE_16_BIT_TICKS                  0
#define configIDLE_SHOULD_YIELD                 1
#define configENABLE_MPU                        0

/* Memory */
#define configSUPPORT_DYNAMIC_ALLOCATION        1
#define configSUPPORT_STATIC_ALLOCATION         0
#define configTOTAL_HEAP_SIZE                   ( 6 * 1024 )

/* Hooks and diagnostics */
#define configUSE_IDLE_HOOK                     0
#define configUSE_TICK_HOOK                     1
#define configCHECK_FOR_STACK_OVERFLOW          2
#define configUSE_MALLOC_FAILED_HOOK            1
#define configUSE_TRACE_FACILITY                1
#define configGENERATE_RUN_TIME_STATS           1
#define configUSE_STATS_FORMATTING_FUNCTIONS    0

uint32_t Metrics_RunTimeCounter(void);

#define portCONFIGURE_TIMER_FOR_RUN_TIME_STATS() ((void)0)
#define portGET_RUN_TIME_COUNTER_VALUE()         Metrics_RunTimeCounter()

void Metrics_SwitchOut(void);
void Metrics_SwitchIn(void);

#define traceTASK_SWITCHED_OUT() Metrics_SwitchOut()
#define traceTASK_SWITCHED_IN()  Metrics_SwitchIn()

/* Disable unneeded kernel features */
#define configUSE_MUTEXES                       1
#define configUSE_RECURSIVE_MUTEXES             1
#define configUSE_COUNTING_SEMAPHORES           0
#define configUSE_TIMERS                        0
#define configUSE_CO_ROUTINES                   0

/* API */
#define INCLUDE_vTaskDelay                     1
#define INCLUDE_xTaskDelayUntil                1
#define INCLUDE_vTaskDelete                    0
#define INCLUDE_vTaskSuspend                   0
#define INCLUDE_uxTaskGetStackHighWaterMark    1
#define INCLUDE_xTaskGetSchedulerState         1

#define configASSERT(x)                         \
    if ((x) == 0) { taskDISABLE_INTERRUPTS(); for (;;) {} }

#endif

#define LAB4_ISR_LATENCY_TEST                  0
#define LAB4_PRIORITY_INVERSION_TEST           0
#define LAB4_STACK_OVERFLOW_TEST               0
#define LAB4_STARVATION_TEST                   0
#define LAB4_QUEUE_EXHAUSTION_TEST             0
#define LAB4_HEAP_EXHAUSTION_TEST              0
#define LAB4_USE_MUTEX                         1