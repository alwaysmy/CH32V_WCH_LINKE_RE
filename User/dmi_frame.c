/**
 * @file    dmi_frame.c
 * @brief   DMI register access over WCH two-wire protocol
 *
 * Wire format (from sub_5A60 + sub_BF34):
 *   Address phase: {(dmi_addr[6:0] << 1) | parity} — 8 bits MSB first
 *   op byte (READ/WRITE) controls internal branch, not on wire
 */

#include "dmi_frame.h"
#include "wire_phy.h"

int dmi_write(uint8_t dmi_addr, uint32_t value)
{
    return wire_xfer(dmi_addr & 0x7F, value, 0, NULL);
}

int dmi_read(uint8_t dmi_addr, uint32_t *value)
{
    uint32_t resp;
    int rc = wire_xfer(dmi_addr & 0x7F, 0, 1, &resp);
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

int dmi_halt_target(void)
{
    return dmi_write(DMI_DMCONTROL, 0x80000001u);
}

int dmi_resume_target(void)
{
    return dmi_write(DMI_DMCONTROL, 0x40000001u);
}
