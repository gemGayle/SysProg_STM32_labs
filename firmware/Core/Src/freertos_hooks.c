
#include "FreeRTOS.h"
#include "task.h"
#include "stm32c0xx_hal.h"

void vApplicationTickHook(void)
{
    /* HAL timebase handled by TIM17 */
}

/* call when task stack overflow detected */
void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    (void)name;

    taskDISABLE_INTERRUPTS();

    for (;;)
    {
    }
}

/* Call when cannot allocate mem */
void vApplicationMallocFailedHook(void)
{
    taskDISABLE_INTERRUPTS();

    for (;;)
    {
    }
}
