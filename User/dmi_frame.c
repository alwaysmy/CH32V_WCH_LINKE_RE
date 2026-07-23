/**
 * @file    dmi_frame.c
 * @brief   DMI register access over WCH two-wire protocol
 * 
 * Each DMI operation = 2 wire_xfer() calls:
 *   1. Address phase: send {reg_addr, op_type} → get ACK
 *   2. Data phase:    write value or read response
 */

#include "dmi_frame.h"
#include "wire_phy.h"

/* ================================================================
 * Address encoding
 * WCH protocol encodes DMI address and operation in the 32-bit
 * payload of the address phase. Format matches sub_BF34/BFFA.
 * ================================================================ */

static uint32_t encode_addr_write(uint8_t dmi_addr)
{
    /* Frame format: {dmi_addr as low bits, op=write flag}
     * Based on sub_BF34: param2<<20 | 0x2000000 pattern */
    return ((uint32_t)dmi_addr << 20) | 0x2000000u;
}

static uint32_t encode_addr_read(uint8_t dmi_addr)
{
    return ((uint32_t)dmi_addr << 20) | 0x2010000u;
}

/* ================================================================
 * DMI operations
 * ================================================================ */

int dmi_write(uint8_t dmi_addr, uint32_t value)
{
    uint32_t ack, resp;

    /* Address phase: tell target which register + write */
    if (wire_xfer(encode_addr_write(dmi_addr), &ack) != WIRE_OK)
        return -1;

    /* Data phase: send the value */
    if (wire_xfer(value, &resp) != WIRE_OK)
        return -2;

    return (resp == 0) ? 0 : -3;
}

int dmi_read(uint8_t dmi_addr, uint32_t *value)
{
    uint32_t ack, resp;

    /* Address phase: tell target which register + read */
    if (wire_xfer(encode_addr_read(dmi_addr), &ack) != WIRE_OK)
        return -1;

    /* Data phase: read response (dummy write to clock out data) */
    if (wire_xfer(0, &resp) != WIRE_OK)
        return -2;

    if (value) *value = resp;
    return 0;
}

int dmi_abstract_cmd(uint32_t cmd)
{
    /* Write cmd | 0x23100000 to DMI_COMMAND register
     * via data0 + command sequence (sub_C904 pattern) */
    if (dmi_write(DMI_DATA0, cmd) != 0) return -1;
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
