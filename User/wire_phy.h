/**
 * @file    wire_phy.h
 * @brief   Two-wire (SWD-like) bit-bang physical layer
 *          PA3=SWDIO, PB1=SWCLK
 *          Reversed from original LinkE sub_5A60 (SWD path)
 */

#ifndef __WIRE_PHY_H__
#define __WIRE_PHY_H__

#include "config.h"

/* ================================================================
 * Bit-bang primitives
 * ================================================================ */

/** Write one bit on SWDIO, then clock it on SWCLK */
void    wire_write_bit(int bit);
/** Read one bit from SWDIO after clocking SWCLK */
int     wire_read_bit(void);
/** Wait N timer ticks */
void    wire_delay(int ticks);

/* ================================================================
 * Byte-level operations
 * ================================================================ */

/** Write one byte (MSB first), clock each bit, return ACK bit */
int     wire_write_byte(uint8_t byte);
/** Read one byte (MSB first) */
uint8_t wire_read_byte(void);

/* ================================================================
 * Frame-level operations (WCH 7-byte DMI frame)
 * ================================================================ */

/**
 * @brief  Send a 7-byte DMI frame and receive response
 * @param  payload   32-bit data payload
 * @param  cmd       DMI register address (0x04=data0, 0x05=data1, etc.)
 * @param  op        DMI operation (DMI_OP_READ=1, DMI_OP_WRITE=2)
 * @param  resp      [out] response payload
 * @return response status byte (0=OK)
 */
int     wire_xfer_frame(uint32_t payload, uint8_t cmd, uint8_t op, uint32_t *resp);

/**
 * @brief  WCH two-wire activation sequence (magic words + idle clocks)
 *         Reversed from sub_5910 + sub_5A60 init
 * @return 0 on success, negative on timeout
 */
int     wire_activate(void);

/**
 * @brief  Initialize two-wire mode: configure PA3/PB1, start TIM2
 */
void    wire_init(void);

#endif /* __WIRE_PHY_H__ */
