/**
 * @file    sdi_printf.c
 * @brief   SDI printf forwarding - poll target DEBUG_DATA0/1 via DMI
 *
 * Reversed from sub_17A4A (wrapper) + sub_17902 (poll body):
 *   1. Check fwd flag; if 0, return
 *   2. Read data0 -> response low byte = payload length
 *   3. len==0: no data, return
 *   4. len>7: clear data0, retry, still bad -> auto-disable
 *   5. 1<=len<=7: read data1, enqueue CDC, write data0=0 (handshake)
 */

#include "sdi_printf.h"
#include "dmi_frame.h"
#include "wire_phy.h"

static uint8_t fwd_enabled = 0;

void sdi_printf_set_enable(uint8_t enable)
{
    if (!enable && fwd_enabled) {
        fwd_enabled = 0;
    } else if (enable && !fwd_enabled) {
        dmi_write(DMI_DATA0, 0);    /* clear stale data */
        Delay_Ms(1);
        fwd_enabled = 1;
    }
}

uint8_t sdi_is_enabled(void) { return fwd_enabled; }

/* Ring buffer for CDC output */
#define CDC_RING_SIZE 128
static uint8_t cdc_ring[CDC_RING_SIZE];
static volatile uint16_t ring_wr = 0, ring_rd = 0;

int sdi_ring_get(uint8_t *byte)
{
    if (ring_wr == ring_rd) return -1;
    *byte = cdc_ring[ring_rd];
    ring_rd = (ring_rd + 1) % CDC_RING_SIZE;
    return 0;
}

uint16_t sdi_ring_count(void)
{
    return (ring_wr - ring_rd) % CDC_RING_SIZE;
}

void sdi_printf_poll(void)
{
    if (!fwd_enabled) return;

    /* Step 1: Read data0 to get payload length */
    uint32_t resp;
    if (dmi_read(DMI_DATA0, &resp) != WIRE_OK) return;

    uint8_t len = resp & 0xFF;
    if (len == 0) return;           /* no data */

    if (len > 7) {
        /* Protocol error: clear and retry once */
        dmi_write(DMI_DATA0, 0);
        Delay_Ms(1);
        dmi_read(DMI_DATA0, &resp);
        if ((resp & 0xFF) > 7) {
            fwd_enabled = 0;        /* auto-disable on persistent error */
        }
        return;
    }

    /* Step 2: Read data1 for remaining payload bytes */
    uint32_t resp1 = 0;
    dmi_read(DMI_DATA1, &resp1);

    /* Assemble payload:
     * data0[31:8] = bytes[0..2], data1[31:0] = bytes[3..6]
     */
    uint8_t payload[7];
    payload[0] = (resp >> 8) & 0xFF;
    payload[1] = (resp >> 16) & 0xFF;
    payload[2] = (resp >> 24) & 0xFF;
    payload[3] = (resp1 >> 0) & 0xFF;
    payload[4] = (resp1 >> 8) & 0xFF;
    payload[5] = (resp1 >> 16) & 0xFF;
    payload[6] = (resp1 >> 24) & 0xFF;

    /* Step 3: Enqueue to CDC ring buffer */
    for (int i = 0; i < len; i++) {
        uint16_t next = (ring_wr + 1) % CDC_RING_SIZE;
        if (next == ring_rd) break;         /* buffer full */
        cdc_ring[ring_wr] = payload[i];
        ring_wr = next;
    }

    /* Step 4: Write data0=0 (handshake: data taken) */
    dmi_write(DMI_DATA0, 0);
}
