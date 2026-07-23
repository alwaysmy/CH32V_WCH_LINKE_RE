/**
 * @file    wire_phy.c
 * @brief   Two-wire bit-bang implementation for PA3(SWDIO) + PB1(SWCLK)
 *          Reversed from original LinkE sub_5A60 SWD path + sub_5910 init.
 *
 * Protocol: WCH proprietary 2-wire debug (not standard ARM SWD).
 * Bit clocking: Set SWDIO value → Set SWCLK HIGH → wait → Set SWCLK LOW → wait
 *
 * Frame format: 7 bytes = { uint32 payload, uint8 cmd, uint8 op, uint8 zero }
 *
 * Activation: Magic word sequence (sub_5910) → 100 idle clocks → ready
 */

#include "wire_phy.h"

/* GPIOA bit-band/register access */
#define GPIOA_BSHR  (*(volatile uint32_t *)0x40010810)
#define GPIOA_BCR   (*(volatile uint32_t *)0x40010814)
#define GPIOA_INDR  (*(volatile uint32_t *)0x40010808)
#define GPIOB_BSHR  (*(volatile uint32_t *)0x40010C10)
#define GPIOB_BCR   (*(volatile uint32_t *)0x40010C14)

/* Timer for bit timing */
#define TIM2_CNT    (*(volatile uint32_t *)(0x40000000 + 0x24))
#define TIM2_CNT16  (*(volatile uint16_t *)(0x40000000 + 0x24))

/* ================================================================
 * Low-level bit-bang primitives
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
        GPIOA_BSHR = SWDIO_BSHR_SET;    /* PA3 HIGH */
    } else {
        GPIOA_BCR  = SWDIO_BSHR_SET;    /* PA3 LOW */
    }
    wire_delay(SWD_BIT_DELAY_TICKS);

    /* Phase 1: Clock HIGH (target samples SWDIO on rising edge) */
    GPIOB_BSHR = SWCLK_BSHR_SET;        /* PB1 HIGH */
    wire_delay(SWD_BIT_DELAY_TICKS);

    /* Phase 2: Clear SWDIO (return to idle LOW) */
    GPIOA_BCR  = SWDIO_BSHR_SET;        /* PA3 LOW */
    wire_delay(SWD_BIT_DELAY_TICKS);

    /* Phase 3: Clock LOW */
    GPIOB_BCR  = SWCLK_BSHR_SET;        /* PB1 LOW */
    wire_delay(SWD_BIT_DELAY_TICKS);
}

int wire_read_bit(void)
{
    int bit;

    /* Release SWDIO (input floating, target drives) */
    /* PA3 -> input floating */
    GPIOA->CFGLR = (GPIOA->CFGLR & ~(0xFu << (SWDIO_BIT * 4)))
                   | (0x4u << (SWDIO_BIT * 4));  /* CNF=01 MODE=00 = floating input */

    wire_delay(SWD_BIT_DELAY_TICKS);

    /* Clock high */
    GPIOB_BSHR = SWCLK_BSHR_SET;
    wire_delay(SWD_BIT_DELAY_TICKS);

    /* Sample SWDIO */
    bit = (GPIOA_INDR >> SWDIO_BIT) & 1;

    /* Clock low */
    GPIOB_BCR  = SWCLK_BSHR_SET;
    wire_delay(SWD_BIT_DELAY_TICKS);

    /* Restore PA3 to output */
    GPIOA->CFGLR = (GPIOA->CFGLR & ~(0xFu << (SWDIO_BIT * 4)))
                   | (0x3u << (SWDIO_BIT * 4));  /* CNF=00 MODE=11 = PP 50MHz */

    return bit;
}

/* ================================================================
 * Byte-level
 * ================================================================ */

static uint8_t compute_parity(uint8_t byte)
{
    byte ^= byte >> 4;
    byte ^= byte >> 2;
    byte ^= byte >> 1;
    return byte & 1;
}

int wire_write_byte(uint8_t byte)
{
    uint8_t parity = compute_parity(byte);
    int i;

    /* MSB first, 8 data bits */
    for (i = 7; i >= 0; i--) {
        wire_write_bit((byte >> i) & 1);
    }
    /* Parity bit */
    wire_write_bit(parity);

    /* Turnaround: target drives response bit */
    return wire_read_bit();
}

uint8_t wire_read_byte(void)
{
    uint8_t byte = 0;
    int i;

    for (i = 7; i >= 0; i--) {
        byte |= (wire_read_bit() << i);
    }
    return byte;
}

/* ================================================================
 * Frame-level: 7-byte WCH DMI frame
 *   byte 0-3: uint32 payload (LE)
 *   byte 4:   uint8 dmi_cmd
 *   byte 5:   uint8 dmi_op
 *   byte 6:   uint8 zero
 * ================================================================ */

int wire_xfer_frame(uint32_t payload, uint8_t cmd, uint8_t op, uint32_t *resp)
{
    int ack, i;
    uint8_t frame[7];

    /* Build frame */
    frame[0] = (payload >>  0) & 0xFF;
    frame[1] = (payload >>  8) & 0xFF;
    frame[2] = (payload >> 16) & 0xFF;
    frame[3] = (payload >> 24) & 0xFF;
    frame[4] = cmd;
    frame[5] = op;
    frame[6] = 0;

    /* Send 7 bytes (56 data bits + 7 parity bits + 7 turnaround bits) */
    for (i = 0; i < 7; i++) {
        ack = wire_write_byte(frame[i]);
        if (ack != 0 && i >= 4) {
            /* Non-zero ACK after cmd byte means error */
            break;
        }
    }

    /* Read 4-byte response */
    if (resp) {
        *resp = 0;
        for (i = 0; i < 4; i++) {
            *resp |= (uint32_t)wire_read_byte() << (i * 8);
        }
    }

    return ack;
}

/* ================================================================
 * Activation sequence (reversed from sub_5910 + sub_5A60 init)
 * ================================================================ */

int wire_activate(void)
{
    int i;

    /* Phase 1: Send 100 idle clock pulses with SWDIO HIGH (sub_5910 init) */
    GPIOA_BSHR = SWDIO_BSHR_SET;    /* SWDIO = 1 */
    for (i = 0; i < 100; i++) {
        GPIOB_BSHR = SWCLK_BSHR_SET;    /* SWCLK = 1 */
        wire_delay(7);
        GPIOB_BCR  = SWCLK_BSHR_SET;    /* SWCLK = 0 */
        wire_delay(7);
    }

    /* Phase 2: Send magic word sequence (sub_3A78 two-wire init) */
    /* 0x5AA50401, 0x5AA80403 */
    {
        uint32_t resp;
        wire_xfer_frame(0x5AA50401, DMI_DATA0, DMI_OP_WRITE, &resp);
        wire_xfer_frame(0x5AA80403, DMI_DATA0, DMI_OP_WRITE, &resp);
    }

    return 0;
}

/* ================================================================
 * Global init
 * ================================================================ */

void wire_init(void)
{
    wire_gpio_init();
    wire_timer_init();

    /* Set initial idle state: SWDIO=HIGH, SWCLK=LOW */
    GPIOA_BSHR = SWDIO_BSHR_SET;
    GPIOB_BCR  = SWCLK_BSHR_SET;
}
