/**
 * @file    dmi_frame.c
 * @brief   DMI register access over WCH two-wire protocol
 *
 * DMI write = wire_xfer(dmi_addr|write_flag, value, is_write)
 * DMI read  = wire_xfer(dmi_addr|read_flag, 0, is_read, &result)
 *
 * The cmd byte encodes the DMI register address and operation.
 * Exact encoding from EP1 group 0x08 handler (sub_13662) analysis:
 *   cmd = (op << 6) | dmi_addr   -- hypothesis, needs hardware verify
 */

#include "dmi_frame.h"
#include "wire_phy.h"

/* ================================================================
 * Command byte encoding for address phase
 * NOTE: exact bit layout UNVERIFIED — needs hardware confirmation
 * ================================================================ */

static uint8_t make_cmd(uint8_t dmi_addr, int is_read)
{
    /* Simplest encoding: addr in low bits, RnW in bit6 */
    return ((is_read ? 1u : 0u) << 6) | (dmi_addr & 0x3F);
}

/* ================================================================
 * DMI operations
 * ================================================================ */

int dmi_write(uint8_t dmi_addr, uint32_t value)
{
    return wire_xfer(make_cmd(dmi_addr, 0), value, 0, NULL);
}

int dmi_read(uint8_t dmi_addr, uint32_t *value)
{
    uint32_t resp;
    int rc = wire_xfer(make_cmd(dmi_addr, 1), 0, 1, &resp);
    if (rc == WIRE_OK && value) *value = resp;
    return rc;
}

int dmi_abstract_cmd(uint32_t cmd)
{
    if (dmi_write(DMI_DATA0, cmd) != WIRE_OK) return -1;
    return dmi_write(DMI_COMMAND, cmd | 0x23100000u);
}

int dmi_progbuf_write(int index, uint32_t value)
{
    if (index < 0 || index > 7) return -1;
    return dmi_write(DMI_PROGBUF0 + index, value);
}

uint32_t dmi_read_dmstatus(void)
{
    uint32_t val = 0;
    dmi_read(DMI_DMSTATUS, &val);
    return val;
}

int dmi_halt_target(void)
{
    return dmi_write(DMI_DMCONTROL, 0x80000001u);
}

int dmi_resume_target(void)
{
    return dmi_write(DMI_DMCONTROL, 0x40000001u);
}
