/**
 * @file    config.h
 * @brief   WCH-Link compatible debugger - Pin/register/state definitions
 * 
 * MCU:    CH32V307VCT6
 * Pins:   PA3=SWDIO, PB1=SWCLK (user design, differs from original LinkE PA13/PA14)
 */

#ifndef __CONFIG_H__
#define __CONFIG_H__

#include "ch32v30x.h"

/* ================================================================
 * GPIO Definitions
 * ================================================================ */

/* Two-wire SWD interface */
#define SWDIO_PORT              GPIOA
#define SWDIO_PIN               GPIO_Pin_3          /* PA3 */
#define SWDIO_BIT               3
#define SWDIO_BSHR_SET          (1u << SWDIO_BIT)   /* 0x0008 */
#define SWCLK_PORT              GPIOB
#define SWCLK_PIN               GPIO_Pin_1          /* PB1 */
#define SWCLK_BIT               1
#define SWCLK_BSHR_SET          (1u << SWCLK_BIT)   /* 0x0002 */

/* Single-wire DMA-driven interface - uses SWDIO pin (PA3) */
#define SINGLE_WIRE_PORT        SWDIO_PORT
#define SINGLE_WIRE_PIN         SWDIO_PIN
#define SINGLE_WIRE_BIT         SWDIO_BIT

/* Timer for two-wire software bit-bang timing */
#define WIRE_TIM               TIM2
#define WIRE_TIM_BASE           (0x40000000u)
#define WIRE_TIM_CNT            (*(volatile uint32_t *)(WIRE_TIM_BASE + 0x24))
#define WIRE_TIM_CNT16          (*(volatile uint16_t *)(WIRE_TIM_BASE + 0x24))
#define WIRE_TIM_PSC            (*(volatile uint16_t *)(WIRE_TIM_BASE + 0x28))
#define WIRE_TIM_ATRLR          (*(volatile uint16_t *)(WIRE_TIM_BASE + 0x2C))
#define WIRE_TIM_CTLR1          (*(volatile uint16_t *)(WIRE_TIM_BASE + 0x00))

/* Timer for single-wire DMA timing (TIM2 CH4 -> PA3) */
#define SDIO_WIRE_TIM           TIM2
#define SDIO_WIRE_TIM_BASE      (0x40000000u)
#define SDIO_WIRE_TIM_CNT       (*(volatile uint16_t *)(SDIO_WIRE_TIM_BASE + 0x24))
#define SDIO_WIRE_TIM_PSC       (*(volatile uint16_t *)(SDIO_WIRE_TIM_BASE + 0x28))
#define SDIO_WIRE_TIM_ATRLR     (*(volatile uint16_t *)(SDIO_WIRE_TIM_BASE + 0x2C))
#define SDIO_WIRE_TIM_DIER      (*(volatile uint16_t *)(SDIO_WIRE_TIM_BASE + 0x0C))

/* DMA channel for single-wire */
/* TIM2_UP -> DMA1_Ch2 (or Ch4 depending on mapping) */
/* CH32V307: TIM2_UP is on DMA1_Ch2 (request 3) */
#define SDIO_DMA_CHANNEL        DMA1_Channel2
#define SDIO_DMA_TC_FLAG        DMA1_FLAG_TC2

/* ================================================================
 * USB Endpoint Configuration (matches LinkE composite device)
 * ================================================================ */

#define EP0_SIZE                64
#define EP1_SIZE                64      /* Vendor command EP (81/82 protocol) */
#define EP2_SIZE                64      /* CMSIS-DAP WinUSB EP */
#define EP3_SIZE                64      /* CDC data EP */
#define EP4_SIZE                8       /* CDC interrupt EP */

/* Endpoint buffer layout in USBHS peripheral */
#define EP1_RX_BUF_ADDR         0x20002568
#define EP1_TX_BUF_ADDR         0x200025A8
#define EP2_RX_BUF_ADDR         0x200024E8
#define EP2_TX_BUF_ADDR         0x20002528
#define EP3_RX_BUF_ADDR         0x20002468
#define EP3_TX_BUF_ADDR         0x200024A8

/* ================================================================
 * Debug Module (DM) DMI Register Addresses (WCH 7-byte frame)
 * ================================================================ */

#define DMI_DATA0               0x04    /* Abstract Data 0 */
#define DMI_DATA1               0x05    /* Abstract Data 1 */
#define DMI_DMCONTROL           0x10    /* Debug Module Control */
#define DMI_DMSTATUS            0x11    /* Debug Module Status */
#define DMI_COMMAND             0x17    /* Abstract Command */
#define DMI_PROGBUF0            0x18    /* Program Buffer 0 */
#define DMI_HARTINFO            0x12    /* Hart Info */

/* DMI operation codes */
#define DMI_OP_READ             0x01
#define DMI_OP_WRITE            0x02

/* Abstract command values */
#define ACMD_ACCESS_REG         0x00000000  /* Base: access register command */

/* ================================================================
 * 7-Byte Frame Buffer Offsets (from gp, matches original firmware)
 * ================================================================ */

/* Frame buffer: 8 bytes at gp-0x7B8 */
/*   [0-3]: uint32 payload (gp-0x7B8) */
/*   [4-5]: uint16 {cmd, op}  (gp-0x7B4) */
/*   [6]:   uint8  padding    (gp-0x7B2) */

/* Response buffer: 8 bytes at gp-0x7AC */
/*   [0-3]: uint32 response_lo */
/*   [4-7]: uint32 response_hi */

/* ================================================================
 * Global State Variables (matching original firmware gp offsets)
 * ================================================================ */

/* State block: 112 bytes (0x70) at 0x200003AC */
/* Key state flags match gp-0x7XX convention */
typedef struct __PACKED {
    uint32_t state_00;          /* gp-0x7B0: general state */
    uint8_t  mode_flags;        /* gp-0x7AF: bit0=1-wire, bit1=SDI/WCH_SDIO */
    uint8_t  resp_status;       /* gp-0x7AE: response status */
    uint8_t  session_cfg;       /* gp-0x7AD: session config */
    uint32_t resp_lo;           /* gp-0x7AC: response low word */
    uint32_t resp_hi;           /* gp-0x7A8: response high word */
    uint8_t  encrypt_key;       /* gp-0x7A2: encryption XOR key */
    uint8_t  slow_flag;         /* gp-0x7A1: low speed flag */
    uint8_t  state_unk_7a0;     /* gp-0x7A0 */
    uint8_t  line_mode;         /* gp-0x79C: 0=1-line, 1=2-line */
    uint8_t  fwd_flag;          /* gp-0x794: SDI forwarding flag */
    uint8_t  usb_busy;          /* gp-0x793: USB busy flag */
    uint8_t  state_unk_78c;     /* gp-0x78C: contains bit6=DAP mode */
    uint8_t  state_unk_78b;     /* gp-0x78B */
    uint8_t  chip_variant;      /* gp-0x779: chip family/variant */
    uint8_t  state_unk_778;     /* gp-0x778 */
    uint8_t  stub_flag;         /* gp-0x77B: stub upload flag */
    uint8_t  ep1_flag;          /* gp-0x7C9: EP1 data pending */
    uint8_t  ep2_flag;          /* gp-0x7C8: EP2 data pending */
    uint8_t  cdc_flag;          /* gp-0x7C5: CDC data pending */
    uint8_t  chip_connected;    /* gp-0x7CA: target connected */
    uint32_t cmd_buf[8];        /* gp-0x7C8..0x7C8+32: EP1 command buffer (0x200027C8) */
} link_state_t;

/* Global state pointer (matches original gp = 0x20002B38) */
extern link_state_t *g_state;

/* ================================================================
 * Protocol Constants
 * ================================================================ */

/* SWD bit-bang timing */
#define SWD_BIT_DELAY_TICKS     7       /* TIM2 ticks per half-bit */

/* WCH_SDIO frame commands */
#define SDIO_CMD_WRITE          0x17    /* Write via DMI command reg */
#define SDIO_CMD_PROGBUF        0x18    /* Write to progbuf0 */

/* Response status codes */
#define RESP_OK                 0
#define RESP_BUSY               1
#define RESP_ERROR              2
#define RESP_PROTO_ERR          3

/* ================================================================
 * Function Declarations
 * ================================================================ */

void config_init(void);
void wire_gpio_init(void);
void wire_timer_init(void);

#endif /* __CONFIG_H__ */
