/**
 * @file    dmi_frame.h
 * @brief   DMI register access over WCH two-wire protocol
 */

#ifndef __DMI_FRAME_H__
#define __DMI_FRAME_H__

#include "config.h"
#include "wire_phy.h"   /* for WIRE_* return codes */

int      dmi_write(uint8_t dmi_addr, uint32_t value);
int      dmi_read(uint8_t dmi_addr, uint32_t *value);
int      dmi_abstract_cmd(uint32_t cmd);
int      dmi_progbuf_write(int index, uint32_t value);
int      dmi_halt_target(void);
int      dmi_resume_target(void);

#endif
