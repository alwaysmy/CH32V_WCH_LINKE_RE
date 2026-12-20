/**
 * @file    config.c
 * @brief   Pin / tick-timer / RST pin initialization
 */

#include "config.h"

/* ---- 调试口 GPIO 初值: SDIO 输入上拉(ODR=1), SCLK 浮空输入, PA6 浮空 ---- */
void wire_gpio_init(void)
{
    GPIO_InitTypeDef g;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    /* 先置 ODR: PA7 高 (上拉/空闲电平), PA5 低 */
    GPIOA->BSHR = SWDIO_BSHR_SET;

    /* PA7 输入上拉 (CFGLR 0b1000, ODR=1 → 上拉) */
    GPIOA->CFGLR = (GPIOA->CFGLR & ~SWDIO_CFGLR_MASK) | SWDIO_IN_PUPD;
    /* PA5 浮空输入 (0b0100) */
    GPIOA->CFGLR = (GPIOA->CFGLR & ~SWCLK_CFGLR_MASK) | (0x4uL << SWCLK_CFGLR_SHIFT);
    /* PA6 浮空输入 (TX 期间不干扰; RX/turnaround 时驱高作上拉辅助) */
    GPIOA->CFGLR = (GPIOA->CFGLR & ~PULLUP_CFGLR_MASK) | PULLUP_IN_FLOAT;

    (void)g;
}

/* ---- TIM2: 位宽 tick 定时器, 自由计数 ----
 * 1 tick = 1.125us — 与官方 TIM8(PSC=17 @16MHz) 半位等宽,
 * 官方半位档: 档1=8 拍 档2=4 拍 档3=1 拍 (线协议规格书 §5) */
void wire_timer_init(void)
{
    TIM_TimeBaseInitTypeDef tim;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    tim.TIM_Prescaler         = (uint16_t)WIRE_TICK_PSC();
    tim.TIM_CounterMode       = TIM_CounterMode_Up;
    tim.TIM_Period            = 0xFFFF;
    tim.TIM_ClockDivision     = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM2, &tim);
    TIM_Cmd(TIM2, ENABLE);
}

/* ---- 基于 TIM2 硬件自由计数的通用超时 (单次轮询间隔 <70ms 无溢出) ---- */
void tim_timeout_start_ms(tim_timeout_t *t, uint32_t ms)
{
    t->last_cnt      = TIM2->CNT;
    t->elapsed_ticks = 0uL;
    t->limit_ticks   = ms * (uint32_t)TIM2_TICKS_PER_MS;
}

uint8_t tim_timeout_expired(tim_timeout_t *t)
{
    uint16_t now = TIM2->CNT;
    uint16_t delta = (uint16_t)(now - t->last_cnt);
    t->last_cnt = now;
    t->elapsed_ticks += (uint32_t)delta;
    return (t->elapsed_ticks >= t->limit_ticks) ? 1u : 0u;
}

/* ---- RST 脚 (原版 PC8 推挽, 默认释放=高) ---- */
void board_rst_init(void)
{
    GPIO_InitTypeDef g;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);

    g.GPIO_Pin   = RST_PIN;
    g.GPIO_Mode  = GPIO_Mode_Out_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(RST_PORT, &g);
    RST_PORT->BSHR = RST_BSHR_SET;
}

void board_rst_drive(uint8_t level)
{
    GPIO_InitTypeDef g;
    g.GPIO_Pin   = RST_PIN;
    g.GPIO_Speed = GPIO_Speed_50MHz;

    if (level == 0u) {
        RST_PORT->BCR  = RST_BSHR_SET;              /* 先置低再切推挽防毛刺 */
        g.GPIO_Mode    = GPIO_Mode_Out_PP;
        GPIO_Init(RST_PORT, &g);
    } else if (level == 1u) {
        RST_PORT->BSHR = RST_BSHR_SET;              /* 先置高再切推挽防毛刺 */
        g.GPIO_Mode    = GPIO_Mode_Out_PP;
        GPIO_Init(RST_PORT, &g);
    } else {
        /* 浮空 (Hi-Z), 对应官方 SetRSTPin(other) */
        g.GPIO_Mode    = GPIO_Mode_IN_FLOATING;
        GPIO_Init(RST_PORT, &g);
    }
}
