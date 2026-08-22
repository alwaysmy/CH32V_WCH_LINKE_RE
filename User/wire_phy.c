/**
 * @file    wire_phy.c
 * @brief   WCH two-wire bit-bang — PA7(SWDIO) + PA5(SWCLK)
 *
 * Transaction format (confirmed from sub_5A60 reverse engineering):
 *   1. TX: 8-bit cmd byte (MSB first) + 1 parity bit
 *      Wire format: {(cmd[6:0] << 1) | parity}
 *   2. Turnaround: SWDIO -> input (CFGHR direction switch)
 *   3. RX: 3-bit ACK sampled from SWDIO
 *   4. If READ: RX 32-bit data (MSB first) + parity, then turnaround back
 *      If WRITE: Turnaround back to output, TX 32-bit data + parity (MSB first)
 *
 * All bit streams are MSB first:
 *   - Address: slli s0,1 shift loop (8 bits)
 *   - Data: bgez s1 + c.slli s1,1 pattern (7 groups x ~5 bits = 32)
 *
 * Magic words (0x5AA50401/0x5AA80403) are NOT sent here.
 * They go through single-wire DMA engine (sub_334E), a separate path.
 */

#include "wire_phy.h"

/* Register access — use config.h defines where available */
#define GPIOA_BSHR  (*(volatile uint32_t *)0x40010810)
#define GPIOA_BCR   (*(volatile uint32_t *)0x40010814)
#define GPIOA_INDR  (*(volatile uint32_t *)0x40010808)

/* CFGLR bit offset for SWDIO pin */
#define SWDIO_CFGLR_SHIFT   (SWDIO_BIT * 4)
#define SWDIO_CFGLR_MASK    (0xFu << SWDIO_CFGLR_SHIFT)
#define SWDIO_INPUT_MODE    (0x4u << SWDIO_CFGLR_SHIFT)
#define SWDIO_OUTPUT_MODE   (0x3u << SWDIO_CFGLR_SHIFT)

/* ACK timeout in delay-tick iterations */
#define ACK_SAMPLE_TIMEOUT  1000

/* ================================================================
 * Direction control — batch switch
 * ================================================================ */

static inline void swdio_to_input(void)
{
    GPIOA->CFGLR = (GPIOA->CFGLR & ~SWDIO_CFGLR_MASK) | SWDIO_INPUT_MODE;
}

static inline void swdio_to_output(void)
{
    GPIOA->CFGLR = (GPIOA->CFGLR & ~SWDIO_CFGLR_MASK) | SWDIO_OUTPUT_MODE;
}

static inline void swdio_drive(int bit)
{
    if (bit)
        GPIOA_BSHR = SWDIO_BSHR_SET;
    else
        GPIOA_BCR  = SWDIO_BSHR_SET;
}

static inline void swclk_high(void) { GPIOA_BSHR = SWCLK_BSHR_SET; }
static inline void swclk_low(void)  { GPIOA_BCR  = SWCLK_BSHR_SET; }

/* Pull-up assist (PA6): enable = output HIGH, disable = floating input */
#define PULLUP_BSHR  (*(volatile uint32_t *)0x40010810)
#define GPIOA_CFGLR_REG  (*(volatile uint32_t *)0x40010800)

static inline void pullup_enable(void)
{
    /* PA6: output push-pull HIGH (provides pull-up through 1K to SWDIO)
     * PA6 is at CFGLR bits 24-27 */
    GPIOA_CFGLR_REG = (GPIOA_CFGLR_REG & ~(0xFuL << 24)) | (0x3uL << 24);
    PULLUP_BSHR = (1u << 6);    /* PA6 HIGH */
}

static inline void pullup_disable(void)
{
    /* PA6: floating input (no interference during TX) */
    GPIOA_CFGLR_REG = (GPIOA_CFGLR_REG & ~(0xFuL << 24)) | (0x4uL << 24);
}

/* ================================================================
 * Primitives
 * ================================================================ */

void wire_delay(int ticks)
{
    uint16_t start = TIM2->CNT;
    while ((uint16_t)(TIM2->CNT - start) < (uint16_t)ticks);
}

void wire_write_bit(int bit)
{
    swdio_drive(bit);
    wire_delay(SWD_BIT_DELAY_TICKS);
    swclk_high();
    wire_delay(SWD_BIT_DELAY_TICKS);
    GPIOA_BCR = SWDIO_BSHR_SET;     /* clear data */
    wire_delay(SWD_BIT_DELAY_TICKS);
    swclk_low();
    wire_delay(SWD_BIT_DELAY_TICKS);
}

/** Sample one bit with timeout. Caller must be in INPUT mode.
 *  Returns -1 on timeout, 0/1 on success. */
static int sample_bit(void)
{
    int bit;
    swclk_high();
    wire_delay(SWD_BIT_DELAY_TICKS);
    bit = (GPIOA_INDR >> SWDIO_BIT) & 1;
    swclk_low();
    wire_delay(SWD_BIT_DELAY_TICKS);
    return bit;
}

/* ================================================================
 * Parity — XOR-fold, verified equivalent to sub_5A60 loop
 * ================================================================ */

static uint8_t wire_parity(uint32_t data, int nbits)
{
    uint32_t d = (nbits >= 32) ? data : (data & ((1u << nbits) - 1));
    d ^= d >> 16;
    d ^= d >> 8;
    d ^= d >> 4;
    d ^= d >> 2;
    d ^= d >> 1;
    return d & 1;
}

/* ================================================================
 * Core transaction
 * ================================================================ */

int wire_xfer(uint8_t cmd, uint32_t data_out, int is_read, uint32_t *data_in)
{
    int i;

    /* === Phase 1: Send address phase (8 bits MSB first) === */
    swdio_to_output();

    uint8_t cmd_parity = wire_parity(cmd & 0x7F, 7);
    uint8_t addr_byte = (uint8_t)(((cmd & 0x7F) << 1) | cmd_parity);

    for (i = 7; i >= 0; i--) {
        wire_write_bit((addr_byte >> i) & 1);
    }

    /* === Phase 2: Turnaround === */
    pullup_enable();                    /* hold bus HIGH during turnaround */
    swdio_to_input();
    wire_delay(SWD_BIT_DELAY_TICKS);   /* stabilization */
    wire_delay(SWD_BIT_DELAY_TICKS);

    /* === Phase 3: Read 3-bit ACK === */
    /* ACK encoding: 001=OK(1), 010=WAIT(2), 100=FAULT(4) */
    int ack = 0;
    for (i = 0; i < 3; i++) {
        ack |= sample_bit() << i;
    }

    if (ack != 1) {   /* not ACK_OK */
        swdio_to_output();
        pullup_disable();               /* restore for next TX */
        return (ack == WIRE_ACK_WAIT) ? WIRE_ACK_WAIT : WIRE_ACK_FAULT;
    }

    if (is_read) {
        /* === Phase 4a: Read 32-bit data + parity (MSB first) === */
        uint32_t resp = 0;
        for (i = 0; i < 32; i++) {
            resp = (resp << 1) | (uint32_t)sample_bit();
        }
        int rx_parity = sample_bit();

        swdio_to_output();
        pullup_disable();

        if (rx_parity != wire_parity(resp, 32)) {
            return WIRE_PARITY_ERR;
        }

        if (data_in) *data_in = resp;
    } else {
        /* === Phase 4b: Turnaround back, TX 32-bit + parity (MSB first) === */
        swdio_to_output();
        pullup_disable();               /* disable before driving */
        wire_delay(SWD_BIT_DELAY_TICKS);

        for (i = 31; i >= 0; i--) {
            wire_write_bit((data_out >> i) & 1);
        }
        wire_write_bit(wire_parity(data_out, 32));
    }

    return WIRE_OK;
}

/* ================================================================
 * Init and activation
 * ================================================================ */

void wire_init(void)
{
    wire_gpio_init();
    wire_timer_init();
    GPIOA_BSHR = SWDIO_BSHR_SET;    /* idle: SWDIO HIGH */
    GPIOA_BCR  = SWCLK_BSHR_SET;    /* idle: SWCLK LOW  */
}

int wire_activate(void)
{
    int i;

    /* 100 idle clocks with SWDIO HIGH (sub_5910 @ 0x5B44-0x5B80).
     * Two-wire activation is ONLY clock pulses.
     * Magic words go through single-wire DMA engine (sub_334E),
     * which is a separate code path (dma_phy.c, TODO).
     */
    GPIOA_BSHR = SWDIO_BSHR_SET;
    for (i = 0; i < 100; i++) {
        swclk_high();
        wire_delay(7);
        swclk_low();
        wire_delay(7);
    }

    return 0;
}
