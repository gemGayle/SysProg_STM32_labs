
#include "stm32c0xx_hal.h"

#include "FreeRTOSConfig.h"

#if LAB4_ISR_LATENCY_TEST
extern void Lab4_NotifyButtonFromISR(void);
#endif

/*
 * HAL timebase: TIM17 1 ms period
 * SysTick is reserved for FreeRTOS
 *
 * This implementation assumes APB1 prescaler = 1
 * as configured in SystemClock_Config().
 */

HAL_StatusTypeDef HAL_InitTick(uint32_t TickPriority)
{
    (void)TickPriority;

    /* enable TIM17 peripheral clock */
    __HAL_RCC_TIM17_CLK_ENABLE();

    /* APB1 prescaler is 1, TIM17 clock = PCLK1. */
    uint32_t timer_clock = HAL_RCC_GetPCLK1Freq();

    if (timer_clock < 1000000U)
    {
        return HAL_ERROR;
    }

    /* TIM17 count freq 1 MHz */
    uint32_t prescaler = (timer_clock / 1000000U) - 1U;

    /* stop timer while reconfigur */
    TIM17->CR1 = 0U;
    TIM17->DIER = 0U;

    TIM17->PSC = prescaler;
    TIM17->ARR = 999U;
    TIM17->CNT = 0U;

    /* load prescaler and autoreload values */
    TIM17->EGR = TIM_EGR_UG;

    /* clear pending update interrupt */
    TIM17->SR = 0U;

    /* enable update interrupt */
    TIM17->DIER = TIM_DIER_UIE;

    /*
     * Highest interrupt priority.
     * No FreeRTOS API is called from this ISR
     */
    HAL_NVIC_SetPriority(TIM17_IRQn, 0U, 0U);
    HAL_NVIC_ClearPendingIRQ(TIM17_IRQn);
    HAL_NVIC_EnableIRQ(TIM17_IRQn);

    /* Start TIM17 counter */
    TIM17->CR1 = TIM_CR1_CEN;

    return HAL_OK;
}

/* TIM17 interrupt handler */
void TIM17_IRQHandler(void)
{
  if ((TIM17->SR & TIM_SR_UIF) != 0U)
  {
    TIM17->SR = (uint32_t)~TIM_SR_UIF;
    HAL_IncTick();

    #if LAB4_ISR_LATENCY_TEST
        if ((HAL_GetTick() % 10U) == 0U)
        {
        Lab4_NotifyButtonFromISR();
        }
    #endif
    }
}

