/**
 * @file    wire_phy.h
 * @brief   WCH two-wire debug physical layer (PA7=SWDIO, PA5=SWCLK)
 *
 * Wire protocol per sub_5A60 call (confirmed by reverse engineering):
 *   TX: 8-bit address/cmd (MSB first) + 1 parity bit
 *   Turnaround
 *   RX: 3-bit ACK from target
 *   If read: RX continues with 32-bit data + 1 parity
 *   If write: Turnaround back, then TX 32-bit data + parity
 */

#ifndef __WIRE_PHY_H__
#define __WIRE_PHY_H__

#include "config.h"

#define WIRE_OK          0
#define WIRE_ACK_WAIT    1
#define WIRE_ACK_FAULT   2
#define WIRE_TIMEOUT    -1

void wire_delay(int ticks);
void wire_write_bit(int bit);
int  wire_read_bit(void);

/**
 * @brief  Execute one WCH two-wire transaction
 * @param  cmd       8-bit command byte (address phase)
 * @param  data_out  32-bit data to write (ignored for reads)
 * @param  is_read   1 for read transaction, 0 for write
 * @param  data_in   [out] 32-bit response (for reads)
 * @return WIRE_OK on success, error code otherwise
 */
int wire_xfer(uint8_t cmd, uint32_t data_out, int is_read, uint32_t *data_in);

void wire_init(void);
int  wire_activate(void);

#endif
