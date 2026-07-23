/**
 * @file    wire_phy.h
 * @brief   WCH two-wire debug physical layer (PA3=SWDIO, PB1=SWCLK)
 * 
 * Wire-level protocol (per sub_5A60 call):
 *   1. Host sends 32-bit data + 1 parity bit (4-phase clock per bit)
 *   2. Turnaround (PA3: output -> input)
 *   3. Target responds (32-bit data + parity, or ACK bits)
 *   4. Turnaround (PA3: input -> output)
 * 
 * A complete DMI transaction uses TWO calls:
 *   wire_xfer(addr_info, &ack)  -- address phase
 *   wire_xfer(data, &resp)      -- data phase
 */

#ifndef __WIRE_PHY_H__
#define __WIRE_PHY_H__

#include "config.h"

/* Result codes */
#define WIRE_OK          0
#define WIRE_ACK_WAIT    2
#define WIRE_ACK_FAULT   4

/* ================================================================
 * Low-level bit-bang
 * ================================================================ */

void wire_delay(int ticks);
void wire_write_bit(int bit);
int  wire_read_bit(void);

/* ================================================================
 * 32-bit transfer (one sub_5A60 call)
 * ================================================================ */

/**
 * @brief  Send 32-bit word + parity, read 32-bit response + parity
 * @param  data_out  32-bit word to send (address phase or data phase)
 * @param  data_in   [out] 32-bit response word
 * @return WIRE_OK (0), WIRE_ACK_WAIT (2), or WIRE_ACK_FAULT (4)
 */
int wire_xfer(uint32_t data_out, uint32_t *data_in);

/**
 * @brief  Send 32-bit word only (no response read)
 */
int wire_write_only(uint32_t data_out);

/* ================================================================
 * Init and activation
 * ================================================================ */

void wire_init(void);
int  wire_activate(void);

#endif
