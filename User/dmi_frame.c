/**
 * @file    dmi_frame.c
 * @brief   DMI access layer - convenience wrappers around wire_phy two-wire engine
 */

#include "dmi_frame.h"
#include "wire_phy.h"

int dmi_write(uint8_t dmi_addr, uint32_t value)
{
    uint32_t resp;
    int rc = wire_xfer_frame(value, dmi_addr, DMI_OP_WRITE, &resp);

    if (rc != 0) return -1;
    /* Check response: expected ACK from target */
    if (resp != 0 && (resp & 0xFF) != 0) return -2;
    return 0;
}

int dmi_read(uint8_t dmi_addr, uint32_t *value)
{
    uint32_t resp;
    int rc = wire_xfer_frame(0, dmi_addr, DMI_OP_READ, &resp);

    if (rc != 0) return -1;
    if (value) *value = resp;
    return 0;
}

int dmi_abstract_cmd(uint32_t cmd)
{
    /* Write command to DMI command register via data0+command sequence */
    /* sub_C904 pattern: write data0=value, then write command=op|0x23100000 */
    uint32_t cmd_word = cmd | 0x23100000u;

    if (dmi_write(DMI_DATA0, cmd) != 0) return -1;
    return dmi_write(DMI_COMMAND, cmd_word);
}

int dmi_progbuf_write(int index, uint32_t value)
{
    if (index < 0 || index > 7) return -1;
    /* progbuf registers: DMI_PROGBUF0 + index */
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
    /* dmcontrol: haltreq=1 (bit31), dmactive=1 (bit0) */
    return dmi_write(DMI_DMCONTROL, 0x80000001u);
}

int dmi_resume_target(void)
{
    /* dmcontrol: haltreq=0, resumereq=1 (bit30), dmactive=1 */
    return dmi_write(DMI_DMCONTROL, 0x40000001u);
}
