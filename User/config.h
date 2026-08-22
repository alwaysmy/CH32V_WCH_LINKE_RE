/**
 * @file    config.h
 * @brief   WCH-Link compatible debugger — Pin/register/protocol definitions
 *
 * MCU:    CH32V307VCT6
 * Pins:   PA7=SWDIO, PA5=SWCLK (user design; original LinkE uses PA13/PA14)
 */

#ifndef __CONFIG_H__
#define __CONFIG_H__

#include "ch32v30x.h"

/* ================================================================
 * GPIO Definitions
 * ================================================================ */

#define SWDIO_PORT              GPIOA
#define SWDIO_PIN               GPIO_Pin_7          /* PA7 */
#define SWDIO_BIT               7
#define SWDIO_BSHR_SET          (1u << SWDIO_BIT)   /* 0x0080 */
#define SWCLK_PORT              GPIOA
#define SWCLK_PIN               GPIO_Pin_5          /* PA5 */
#define SWCLK_BIT               5
#define SWCLK_BSHR_SET          (1u << SWCLK_BIT)   /* 0x0020 */

/* Pull-up assist pin: PA6, connected to SWDIO via 1K resistor
 * (mimics original LinkE PC6+1K->SWDIO design)
 * During turnaround/RX: PA6 = output HIGH (provides pull-up)
 * During TX: PA6 = floating input (no interference)
 */
#define PULLUP_PORT             GPIOA
#define PULLUP_PIN              GPIO_Pin_6          /* PA6 */
#define PULLUP_BIT              6
#define PULLUP_BSHR_SET         (1u << PULLUP_BIT)  /* 0x0040 */

/* Single-wire uses SWDIO pin (PA7) with TIM3_CH2 PWM (TODO) */
#define SINGLE_WIRE_BIT         SWDIO_BIT

/* ================================================================
 * Timing
 * ================================================================ */

#define SWD_BIT_DELAY_TICKS     7       /* TIM2 ticks per bit-bang phase */

/* Single-wire DMA timer (TIM3 CH2 -> PA7, TODO) */
#define SDIO_DMA_TIM            TIM3
#define SDIO_DMA_CHANNEL        DMA1_Channel3

/* ================================================================
 * DMI Register Addresses (RISC-V Debug Spec + WCH)
 * ================================================================ */

#define DMI_DATA0               0x04
#define DMI_DATA1               0x05
#define DMI_DMCONTROL           0x10
#define DMI_DMSTATUS            0x11
#define DMI_COMMAND             0x17
#define DMI_PROGBUF0            0x18

#define DMI_OP_READ             0x01
#define DMI_OP_WRITE            0x02

/* Init functions (config.c) */
void wire_gpio_init(void);
void wire_timer_init(void);

#endif /* __CONFIG_H__ */
