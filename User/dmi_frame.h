/**
 * @file    dmi_frame.h
 * @brief   DMI access layer over WCH two-wire protocol
 *          Convenience wrappers around wire_xfer_frame()
 */

#ifndef __DMI_FRAME_H__
#define __DMI_FRAME_H__

#include "config.h"

/**
 * @brief  Write a DMI register
 * @param  dmi_addr  DMI register address (0x04-0x20)
 * @param  value     value to write
 * @return 0 on success, negative on error
 */
int dmi_write(uint8_t dmi_addr, uint32_t value);

/**
 * @brief  Read a DMI register
 * @param  dmi_addr  DMI register address
 * @param  value     [out] read value
 * @return 0 on success, negative on error
 */
int dmi_read(uint8_t dmi_addr, uint32_t *value);

/**
 * @brief  Execute an abstract command via the DMI command register
 * @param  cmd       abstract command value
 * @return 0 on success
 */
int dmi_abstract_cmd(uint32_t cmd);

/**
 * @brief  Write to program buffer (for ramcode upload)
 * @param  index     progbuf index (0-7)
 * @param  value     word to write
 * @return 0 on success
 */
int dmi_progbuf_write(int index, uint32_t value);

/**
 * @brief  Read dmstatus register
 * @return dmstatus value, 0 if read failed
 */
uint32_t dmi_read_dmstatus(void);

/**
 * @brief  Halt target CPU via dmcontrol.haltreq
 * @return 0 on success
 */
int dmi_halt_target(void);

/**
 * @brief  Resume target CPU (clear haltreq)
 * @return 0 on success
 */
int dmi_resume_target(void);

#endif /* __DMI_FRAME_H__ */
