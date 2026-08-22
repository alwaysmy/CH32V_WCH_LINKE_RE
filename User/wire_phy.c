/**
 * @file    wire_phy.c
 * @brief   WCH two-wire bit-bang — PA7(SWDIO) + PA5(SWCLK)
 *
 * Transaction format (confirmed from sub_5A60 reverse engineering):
 *   1. TX: 8-bit cmd byte (MSB first) + 1 parity bit
 *   2. Turnaround: SWDIO -> input (CFGHR direction switch)
 *   3. RX: 3-bit ACK sampled from SWDIO
 *   4. If READ: RX 32-bit data (MSB first) + parity, then turnaround back
 *      If WRITE: Turnaround back to output, TX 32-bit data + parity (MSB first)
 *
 * All bit streams are MSB first:
 *   - Address phase: sub_5A60 slli s0,1 shift loop (8 bits)
 *   - Data phase: sub_5A60 bgez s1 + c.slli s1,1 pattern (7 groups x ~5 bits = 32)
 *   - Parity is appended after the last data bit in each phase
 * Bit clocking: 4-phase per bit (sub_5A60 template):
 *   Phase 0: Set SWDIO -> wait 7 ticks
 *   Phase 1: Set SWCLK HIGH -> wait 7
 *   Phase 2: Clear SWDIO -> wait 7
 *   Phase 3: Clear SWCLK -> wait 7
 */

#include "wire_phy.h"

#define GPIOA_BSHR  (*(volatile uint32_t *)0x40010810)
#define GPIOA_BCR   (*(volatile uint32_t *)0x40010814)
#define GPIOA_INDR  (*(volatile uint32_t *)0x40010808)

#define TIM2_CNT16  (*(volatile uint16_t *)(0x40000000 + 0x24))

/* CFGLR bit offset for SWDIO pin */
#define SWDIO_CFGLR_SHIFT   (SWDIO_BIT * 4)
#define SWDIO_CFGLR_MASK    (0xFu << SWDIO_CFGLR_SHIFT)
#define SWDIO_INPUT_MODE    (0x4u << SWDIO_CFGLR_SHIFT)   /* CNF=01 MODE=00 floating */
#define SWDIO_OUTPUT_MODE   (0x3u << SWDIO_CFGLR_SHIFT)   /* CNF=00 MODE=11 PP 50MHz */

/* ================================================================
 * Direction control — batch switch (not per-bit)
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

/* ================================================================
 * Primitives
 * ================================================================ */

void wire_delay(int ticks)
{
    uint16_t start = TIM2_CNT16;
    while ((uint16_t)(TIM2_CNT16 - start) < (uint16_t)ticks);
}

/** Write one bit with 4-phase clocking. Caller must be in OUTPUT mode. */
void wire_write_bit(int bit)
{
    /* Phase 0: set data */
    swdio_drive(bit);
    wire_delay(SWD_BIT_DELAY_TICKS);
    /* Phase 1: clock rise (target samples here) */
    swclk_high();
    wire_delay(SWD_BIT_DELAY_TICKS);
    /* Phase 2: clear data */
    GPIOA_BCR = SWDIO_BSHR_SET;
    wire_delay(SWD_BIT_DELAY_TICKS);
    /* Phase 3: clock fall */
    swclk_low();
    wire_delay(SWD_BIT_DELAY_TICKS);
}

/** Sample one bit on the rising clock edge. Caller must be in INPUT mode.
 *  Does NOT switch direction — caller handles batch switching. */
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
 * Parity (verified equivalent to sub_5A60 XOR loop)
 * sub_5A60: a4=0, loop 32 times {a4^=a2; a4&=0xFF; a2>>=1} → a4&1
 * Optimized: XOR-fold + mask, verified equivalent on 300 random values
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
 * Core transaction — matches sub_5A60 protocol structure
 * ================================================================ */

int wire_xfer(uint8_t cmd, uint32_t data_out, int is_read, uint32_t *data_in)
{
    int ack0, ack1, ack2;
    int i;

    /* === Phase 1: Send address phase (8 bits MSB first) ===
     * Wire format: {cmd[6:0], parity} — matches sub_5A60's slli s0,1
     * The original shifts cmd left by 1, putting the parity in bit0.
     */
    swdio_to_output();

    uint8_t cmd_parity = wire_parity(cmd & 0x7F, 7);
    uint8_t addr_byte = (uint8_t)((cmd << 1) | cmd_parity);

    for (i = 7; i >= 0; i--) {
        wire_write_bit((addr_byte >> i) & 1);
    }

    /* === Phase 2: Turnaround — switch SWDIO to input === */
    swdio_to_input();
    /* Stabilization delay after direction switch (matches original's
     * CFGHR write → timer wait sequence before sampling) */
    wire_delay(SWD_BIT_DELAY_TICKS);
    wire_delay(SWD_BIT_DELAY_TICKS);

    /* === Phase 3: Read 3-bit ACK === */
    ack0 = sample_bit();
    ack1 = sample_bit();
    ack2 = sample_bit();

    /* ACK encoding: 001=OK(1), 010=WAIT(2), 100=FAULT(4) — LSB first */
    int ack = ack0 | (ack1 << 1) | (ack2 << 2);

    if (ack != 1) {   /* 001 = ACK_OK */
        /* Not OK: turn around back and return error */
        swdio_to_output();
        return (ack == 2) ? WIRE_ACK_WAIT : WIRE_ACK_FAULT;
    }

    if (is_read) {
        /* === Phase 4a: Read 32-bit data + parity (MSB first) === */
        uint32_t resp = 0;
        for (i = 0; i < 32; i++) {
            resp = (resp << 1) | (uint32_t)sample_bit();
        }
        int rx_parity = sample_bit();

        /* Verify parity */
        if (rx_parity != wire_parity(resp, 32)) {
            swdio_to_output();
            return WIRE_TIMEOUT;   /* parity error */
        }

        if (data_in) *data_in = resp;

        /* Turnaround back to output */
        swdio_to_output();
    } else {
        /* === Phase 4b: Turnaround back, then write 32-bit data + parity ===
         * MSB first — confirmed from sub_5A60's bgez s1 + c.slli s1,1 pattern:
         * bgez checks bit31(MSB), slli shifts left to expose next bit at MSB.
         * 7 groups of this pattern in sub_5A60 cover all 32 bits.
         */
        swdio_to_output();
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
    /* Idle: SWDIO=HIGH, SWCLK=LOW */
    GPIOA_BSHR = SWDIO_BSHR_SET;
    GPIOA_BCR  = SWCLK_BSHR_SET;
}

int wire_activate(void)
{
    int i;

    /* 100 idle clocks with SWDIO HIGH (sub_5910) */
    GPIOA_BSHR = SWDIO_BSHR_SET;
    for (i = 0; i < 100; i++) {
        swclk_high();
        wire_delay(7);
        swclk_low();
        wire_delay(7);
    }

    /* Magic words via full transactions (sub_3A78 @ 0x3A92):
     *   frame 1: cmd=0x7E, payload=0x5AA50401
     *   frame 2: cmd=0x7D, payload=0x5AA80403
     */
    uint32_t resp;
    wire_xfer(0x7E, 0x5AA50401, 0, &resp);
    wire_xfer(0x7D, 0x5AA80403, 0, &resp);

    return 0;
}
