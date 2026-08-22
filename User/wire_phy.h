/**
 * @file    wire_phy.h
 * @brief   WCH two-wire debug physical layer (PA7=SWDIO, PA5=SWCLK)
 *
 * All error codes are negative. Success is 0.
 */

#ifndef __WIRE_PHY_H__
#define __WIRE_PHY_H__

#include "config.h"

/* Return codes */
#define WIRE_OK            0    /* success */
#define WIRE_ACK_WAIT     -1    /* target returned WAIT */
#define WIRE_ACK_FAULT    -2    /* target returned FAULT or no response */
#define WIRE_PARITY_ERR   -3    /* parity check failed on received data */
#define WIRE_TIMEOUT      -4    /* timeout waiting for response */

void wire_delay(int ticks);
void wire_write_bit(int bit);

int wire_xfer(uint8_t cmd, uint32_t data_out, int is_read, uint32_t *data_in);
void wire_init(void);
int  wire_activate(void);

#endif
