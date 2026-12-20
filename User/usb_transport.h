/**
 * @file    usb_transport.h
 * @brief   Thin USB transport abstraction layer
 *
 * Decouples protocol and application modules (main.c, cmd_parser.c, flash_prog.c)
 * from the underlying USB device controller driver (WCH USBHS now; CherryUSB +
 * WinUSB in Step 2).
 */

#ifndef __USB_TRANSPORT_H__
#define __USB_TRANSPORT_H__

#include <stdint.h>

typedef struct {
    uint8_t  bus_reset;
    uint8_t  ep1_ready;
    uint16_t ep1_len;
    uint8_t  ep2_ready;
    uint16_t ep2_len;
} usb_rx_events_t;

void     usb_transport_init(void);
void     usb_transport_irq_lock(void);
void     usb_transport_irq_unlock(void);
uint16_t usb_transport_bulk_mps(void);
uint8_t  usb_transport_ep_tx_ready(uint8_t ep);
void     usb_transport_ep_send(uint8_t ep, const uint8_t *data, uint16_t len);
void     usb_transport_ep_rx_rearm(uint8_t ep);
uint8_t *usb_transport_ep_rx_buf(uint8_t ep);
void     usb_transport_poll_events(usb_rx_events_t *ev);

#endif /* __USB_TRANSPORT_H__ */
