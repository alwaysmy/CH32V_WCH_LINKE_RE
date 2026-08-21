/**
 * @file    dmi_frame.c
 * @brief   DMI register access over WCH two-wire protocol
 *
 * Wire format (confirmed from sub_5A60 + sub_BF34 reverse engineering):
 *
 *   Address phase (8 bits MSB first):
 *     bit[7]   = parity of cmd[6:0]
 *     bit[6:0] = cmd byte (DMI address)
 *
 *   The op byte (READ=0x01 / WRITE=0x02) is passed as a1 high byte to
 *   sub_5A60 and controls the internal read/write branch. It does NOT
 *   go on the wire directly.
 *
 *   A complete DMI write:
 *     wire_xfer(cmd=dmi_addr, data=value, is_write)
 *   A complete DMI read:
 *     wire_xfer(cmd=dmi_addr, data=0, is_read) -> resp
 */

#include "dmi_frame.h"
#include "wire_phy.h"

int dmi_write(uint8_t dmi_addr, uint32_t value)
{
    /* cmd = DMI address (low 7 bits), op=WRITE handled by wire_xfer */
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
