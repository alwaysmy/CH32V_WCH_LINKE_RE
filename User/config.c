/**
 * @file    config.c
 * @brief   Pin and peripheral initialization
 */

#include "config.h"

link_state_t *g_state = (link_state_t *)0x200003AC;

void config_init(void)
{
    /* System already initialized by SystemInit() */
    /* g_state points to the 0x70-byte state block (BSS zeroed) */
}

/**
 * @brief  Initialize PA3(SWDIO) + PB1(SWCLK) for two-wire mode
 *         PA3: output push-pull 50MHz
 *         PB1: output push-pull 50MHz
 */
void wire_gpio_init(void)
{
    GPIO_InitTypeDef g = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    /* PA3: SWDIO - push-pull output */
    g.GPIO_Pin   = SWDIO_PIN;
    g.GPIO_Mode  = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(SWDIO_PORT, &g);

    /* PB1: SWCLK - push-pull output */
    g.GPIO_Pin   = SWCLK_PIN;
    g.GPIO_Mode  = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(SWCLK_PORT, &g);
}

/**
 * @brief  Initialize TIM2 for bit-bang timing
 *         HCLK = 96MHz, PSC=9 -> 9.6MHz tick, CNT delay = 7 -> ~0.73us per wait
 *         (Matching original firmware's 7-tick delay)
 */
void wire_timer_init(void)
{
    TIM_TimeBaseInitTypeDef tim = {0};

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    tim.TIM_Prescaler         = 0;         /* 48MHz / (0+1) = 48MHz -> 20.8ns/tick */
    tim.TIM_CounterMode       = TIM_CounterMode_Up;
    tim.TIM_Period            = 0xFFFF;    /* free-running */
    tim.TIM_ClockDivision     = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM2, &tim);
    TIM_Cmd(TIM2, ENABLE);
}
