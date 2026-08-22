/**
 * @file    config.c
 * @brief   Pin and peripheral initialization
 */

#include "config.h"

void wire_gpio_init(void)
{
    GPIO_InitTypeDef g = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    g.GPIO_Pin   = SWDIO_PIN;
    g.GPIO_Mode  = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(SWDIO_PORT, &g);

    g.GPIO_Pin   = SWCLK_PIN;
    GPIO_Init(SWCLK_PORT, &g);

    /* PA6: Pull-up assist (connects to PA7 via 1K resistor)
     * Start as floating input (inactive). Enabled during RX/turnaround. */
    g.GPIO_Pin   = PULLUP_PIN;
    g.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    GPIO_Init(PULLUP_PORT, &g);
}

/**
 * TIM2 for bit-bang timing: APB1=48MHz, PSC=0 -> 20.8ns/tick.
 * 7 ticks per phase ≈ 146ns. Full bit ≈ 583ns (~1.7MHz).
 */
void wire_timer_init(void)
{
    TIM_TimeBaseInitTypeDef tim = {0};

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    tim.TIM_Prescaler         = 0;
    tim.TIM_CounterMode       = TIM_CounterMode_Up;
    tim.TIM_Period            = 0xFFFF;
    tim.TIM_ClockDivision     = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM2, &tim);
    TIM_Cmd(TIM2, ENABLE);
}
