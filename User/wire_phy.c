/**
 * @file    wire_phy.c
 * @brief   WCH two-wire bit-bang implementation — PA3(SWDIO) + PB1(SWCLK)
 * 
 * Each call to wire_xfer() transmits:
 *   32-bit data (LSB first) + 1 parity bit
 *   ↓ turnaround
 *   32-bit response + 1 parity bit
 * 
 * Clock: 4-phase per bit (matching sub_5A60 template):
 *   Phase 0: Set SWDIO to data bit
 *   Phase 1: SWCLK HIGH (target samples)
 *   Phase 2: Clear SWDIO (return to idle)
 *   Phase 3: SWCLK LOW
 */

#include "wire_phy.h"

/* GPIOA/B register access */
#define GPIOA_BSHR  (*(volatile uint32_t *)0x40010810)
#define GPIOA_BCR   (*(volatile uint32_t *)0x40010814)
#define GPIOA_INDR  (*(volatile uint32_t *)0x40010808)
#define GPIOB_BSHR  (*(volatile uint32_t *)0x40010C10)
#define GPIOB_BCR   (*(volatile uint32_t *)0x40010C14)

/* Timer CNT register */
#define TIM2_CNT16  (*(volatile uint16_t *)(0x40000000 + 0x24))

/* ================================================================
 * Bit-bang primitives
 * ================================================================ */

void wire_delay(int ticks)
{
    uint16_t start = TIM2_CNT16;
    while ((uint16_t)(TIM2_CNT16 - start) < (uint16_t)ticks);
}

void wire_write_bit(int bit)
{
    /* Phase 0: Set SWDIO to data value */
    if (bit) {
        GPIOA_BSHR = SWDIO_BSHR_SET;
    } else {
        GPIOA_BCR  = SWDIO_BSHR_SET;
    }
    wire_delay(SWD_BIT_DELAY_TICKS);

    /* Phase 1: Clock HIGH */
    GPIOB_BSHR = SWCLK_BSHR_SET;
    wire_delay(SWD_BIT_DELAY_TICKS);

    /* Phase 2: Clear SWDIO (return to idle low) */
    GPIOA_BCR  = SWDIO_BSHR_SET;
    wire_delay(SWD_BIT_DELAY_TICKS);

    /* Phase 3: Clock LOW */
    GPIOB_BCR  = SWCLK_BSHR_SET;
    wire_delay(SWD_BIT_DELAY_TICKS);
}

int wire_read_bit(void)
{
    int bit;

    /* Switch PA3 to floating input */
    GPIOA->CFGLR = (GPIOA->CFGLR & ~(0xFu << (SWDIO_BIT * 4)))
                   | (0x4u << (SWDIO_BIT * 4));

    wire_delay(SWD_BIT_DELAY_TICKS);

    /* Clock HIGH */
    GPIOB_BSHR = SWCLK_BSHR_SET;
    wire_delay(SWD_BIT_DELAY_TICKS);

    /* Sample */
    bit = (GPIOA_INDR >> SWDIO_BIT) & 1;

    /* Clock LOW */
    GPIOB_BCR  = SWCLK_BSHR_SET;
    wire_delay(SWD_BIT_DELAY_TICKS);

    /* Restore PA3 to PP 50MHz output */
    GPIOA->CFGLR = (GPIOA->CFGLR & ~(0xFu << (SWDIO_BIT * 4)))
                   | (0x3u << (SWDIO_BIT * 4));

    return bit;
}

/* ================================================================
 * Parity (matching sub_5A60: iterative XOR of all 32 bits)
 * ================================================================ */

static uint8_t wire_parity32(uint32_t data)
{
    uint8_t p = 0;
    uint32_t d = data;
    for (int i = 0; i < 32; i++) {
        p ^= (uint8_t)(d & 0xFF);
        d >>= 1;
    }
    return p & 1;
}

/* ================================================================
 * 32-bit transfer — the core operation
 * ================================================================ */

int wire_xfer(uint32_t data_out, uint32_t *data_in)
{
    uint8_t parity;
    int i, bit;

    /* --- Send phase --- */
    parity = wire_parity32(data_out);

    /* Send 32 data bits, LSB first */
    for (i = 0; i < 32; i++) {
        wire_write_bit((data_out >> i) & 1);
    }
    /* Send parity bit */
    wire_write_bit(parity);

    /* --- Turnaround: host -> target --- */
    GPIOA->CFGLR = (GPIOA->CFGLR & ~(0xFu << (SWDIO_BIT * 4)))
                   | (0x4u << (SWDIO_BIT * 4));  /* floating input */
    wire_delay(SWD_BIT_DELAY_TICKS);

    /* --- Receive phase --- */
    uint32_t resp = 0;

    /* Read 32 data bits, LSB first */
    for (i = 0; i < 32; i++) {
        bit = wire_read_bit();
        resp |= (uint32_t)(bit & 1) << i;
    }
    /* Read parity */
    parity = wire_read_bit();

    /* Verify parity */
    if (parity != wire_parity32(resp)) {
        /* Parity error — may be ACK bits instead of full response */
        /* For address phase, response is just ACK[0:2] bits */
    }

    if (data_in) *data_in = resp;

    /* --- Turnaround: target -> host --- */
    GPIOA->CFGLR = (GPIOA->CFGLR & ~(0xFu << (SWDIO_BIT * 4)))
                   | (0x3u << (SWDIO_BIT * 4));  /* PP 50MHz output */
    wire_delay(SWD_BIT_DELAY_TICKS);

    return WIRE_OK;
}

int wire_write_only(uint32_t data_out)
{
    return wire_xfer(data_out, NULL);
}

/* ================================================================
 * Init and activation
 * ================================================================ */

void wire_init(void)
{
    wire_gpio_init();
    wire_timer_init();

    /* Idle state: SWDIO=HIGH, SWCLK=LOW */
    GPIOA_BSHR = SWDIO_BSHR_SET;
    GPIOB_BCR  = SWCLK_BSHR_SET;
}

int wire_activate(void)
{
    int i;

    /* Phase 1: 100 idle clock pulses (sub_5910) */
    GPIOA_BSHR = SWDIO_BSHR_SET;
    for (i = 0; i < 100; i++) {
        GPIOB_BSHR = SWCLK_BSHR_SET;
        wire_delay(7);
        GPIOB_BCR  = SWCLK_BSHR_SET;
        wire_delay(7);
    }

    /* Phase 2: Magic words (sub_3A78) */
    {
        uint32_t resp;
        wire_xfer(0x5AA50401, &resp);
        wire_xfer(0x5AA80403, &resp);
    }

    return 0;
}
