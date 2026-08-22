/**
 * @file    wire_phy.c
 * @brief   WCH two-wire bit-bang — PA7(data) + PA5(clock)
 *
 * Transaction format (ALL verified from sub_5A60 disassembly):
 *
 *   TX address: {cmd[6:0], 0} = (cmd << 1), 8 bits MSB first.
 *     No parity bit. slli s0,1 shifts left, LSB fills with zero.
 *     The XOR loop at 0x5B1C is dead code (result never used).
 *
 *   Turnaround: direction switch -> wait7 -> CLK_HIGH -> wait7 ->
 *               CLK_LOW+DATA_LOW -> wait7 -> CLK_HIGH -> sample immediately
 *               (3 clock cycles, no delay between CLK_HIGH and sample)
 *
 *   RX data: 32 bits MSB first + 1 bit. No parity verification.
 *     Original samples bits but does not check parity.
 *
 *   TX data: 32 bits MSB first + 1 bit.
 *
 *   No START/STOP conditions. No ACK checking (gp-0x7A7 write-only).
 *   No retry mechanism found in firmware.
 */

#include "wire_phy.h"

#define GPIOA_BSHR  (*(volatile uint32_t *)0x40010810)
#define GPIOA_BCR   (*(volatile uint32_t *)0x40010814)
#define GPIOA_INDR  (*(volatile uint32_t *)0x40010808)

/* CFGLR bit offset for SWDIO pin (PA7 = bits 28-31) */
#define SWDIO_CFGLR_SHIFT   (SWDIO_BIT * 4)
#define SWDIO_CFGLR_MASK    (0xFu << SWDIO_CFGLR_SHIFT)
#define SWDIO_INPUT_MODE    (0x4u << SWDIO_CFGLR_SHIFT)
#define SWDIO_OUTPUT_MODE   (0x3u << SWDIO_CFGLR_SHIFT)

/* ================================================================
 * Direction control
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
static inline void pullup_enable(void)
{
    /* PA6: CFGLR bits 24-27, set to PP output */
    GPIOA->CFGLR = (GPIOA->CFGLR & ~(0xFuL << 24)) | (0x3uL << 24);
    GPIOA_BSHR = (1u << 6);    /* PA6 HIGH */
}

static inline void pullup_disable(void)
{
    /* PA6: floating input */
    GPIOA->CFGLR = (GPIOA->CFGLR & ~(0xFuL << 24)) | (0x4uL << 24);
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
    /* Phase 0: set data */
    swdio_drive(bit);
    wire_delay(SWD_BIT_DELAY_TICKS);
    /* Phase 1: clock high (target samples here) */
    swclk_high();
    wire_delay(SWD_BIT_DELAY_TICKS);
    /* Phase 2: clear data */
    GPIOA_BCR = SWDIO_BSHR_SET;
    wire_delay(SWD_BIT_DELAY_TICKS);
    /* Phase 3: clock low */
    swclk_low();
    wire_delay(SWD_BIT_DELAY_TICKS);
}

/** Sample one bit on rising edge. NO delay between clk_high and read.
 *  Matching original: BSHR then immediately lw INDR (0x5D62-0x5D6A).
 *  Caller must be in INPUT mode. */
static int sample_bit(void)
{
    int bit;
    swclk_high();
    bit = (GPIOA_INDR >> SWDIO_BIT) & 1;   /* sample IMMEDIATELY after high */
    wire_delay(SWD_BIT_DELAY_TICKS);
    swclk_low();
    wire_delay(SWD_BIT_DELAY_TICKS);
    return bit;
}

/* ================================================================
 * Parity for write data — XOR-fold
 * Note: the address phase does NOT use parity (slli fills LSB=0).
 * But the write data phase DOES send a parity bit at the end.
 * ================================================================ */

static uint8_t wire_parity(uint32_t data)
{
    data ^= data >> 16;
    data ^= data >> 8;
    data ^= data >> 4;
    data ^= data >> 2;
    data ^= data >> 1;
    return data & 1;
}

/* ================================================================
 * Core transaction — all details verified from sub_5A60
 * ================================================================ */

int wire_xfer(uint8_t cmd, uint32_t data_out, int is_read, uint32_t *data_in)
{
    int i;

    /* === Phase 1: Send address phase ===
     * Wire format: {(cmd[6:0] << 1)} — 8 bits MSB first, LSB=0.
     * NO parity. slli s0,1 just shifts left and fills LSB with zero.
     * The XOR parity loop at 0x5B1C is dead code (result discarded).
     */
    swdio_to_output();

    uint8_t addr_byte = (uint8_t)(cmd << 1);   /* LSB=0 naturally */

    for (i = 7; i >= 0; i--) {
        wire_write_bit((addr_byte >> i) & 1);
    }

    /* === Phase 2: Turnaround — exactly 3 clocks ===
     * Verified from sub_5A60 @ 0x5CE4-0x5D6A:
     *   CFGHR direction switch (no clock toggles)
     *   Wait 7 ticks (stabilization)
     *   Clock 1: CLK HIGH -> wait 7
     *   Clock 2: CLK LOW + DATA LOW -> wait 7
     *   Clock 3: CLK HIGH -> sample INDR immediately (zero delay)
     */
    pullup_enable();
    swdio_to_input();
    wire_delay(SWD_BIT_DELAY_TICKS);

    /* Clock 1: HIGH */
    swclk_high();
    wire_delay(SWD_BIT_DELAY_TICKS);
    /* Clock 2: LOW + data low */
    swclk_low();
    GPIOA_BCR = SWDIO_BSHR_SET;
    wire_delay(SWD_BIT_DELAY_TICKS);
    /* Clock 3: HIGH then sample immediately (no delay!) */
    swclk_high();

    /* Sample one bit on this rising edge.
     * Original stores to gp-0x7A7 but never reads it back.
     * We match this behavior: store but do not branch. */
    {
        volatile uint32_t indr = GPIOA_INDR;
        (void)indr;   /* sampled but unused, matching original */
    }

    swclk_low();
    wire_delay(SWD_BIT_DELAY_TICKS);

    if (is_read) {
        /* === Read phase: 33 bits MSB first ===
         * Continue sampling on each rising edge.
         * No parity verification (original does not check).
         */
        uint32_t resp = 0;
        for (i = 0; i < 32; i++) {
            resp = (resp << 1) | (uint32_t)sample_bit();
        }
        /* One more bit (parity position) - clock it out but ignore value */
        (void)sample_bit();

        swdio_to_output();
        pullup_disable();

        if (data_in) *data_in = resp;
    } else {
        /* === Write phase: 32 bits + 1 parity-position bit, MSB first === */
        swdio_to_output();
        pullup_disable();
        wire_delay(SWD_BIT_DELAY_TICKS);

        for (i = 31; i >= 0; i--) {
            wire_write_bit((data_out >> i) & 1);
        }
        /* Parity-position bit: original sends the XOR result here
         * (computed by the dead-code loop). We compute it correctly. */
        uint8_t p = wire_parity(data_out);
        wire_write_bit(p);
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
    GPIOA_BSHR = SWDIO_BSHR_SET;    /* idle: DATA HIGH */
    GPIOA_BCR  = SWCLK_BSHR_SET;    /* idle: CLOCK LOW  */
}

int wire_activate(void)
{
    int i;

    /* 100 idle clocks with DATA HIGH (sub_5910).
     * Magic words go through single-wire DMA engine (sub_334E),
     * a completely separate code path. */
    GPIOA_BSHR = SWDIO_BSHR_SET;
    for (i = 0; i < 100; i++) {
        swclk_high();
        wire_delay(7);
        swclk_low();
        wire_delay(7);
    }

    return 0;
}
