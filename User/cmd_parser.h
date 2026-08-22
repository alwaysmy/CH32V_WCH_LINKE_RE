/**
 * @file    cmd_parser.h
 * @brief   EP1 vendor command parser (81/82 protocol)
 *          Reversed from sub_12CAA (10348B, 14 command groups)
 */

#ifndef __CMD_PARSER_H__
#define __CMD_PARSER_H__

#include "config.h"

/* Command buffer size (matches original 0x3C = 60 bytes) */
#define CMD_BUF_SIZE    64

/* Response buffer */
extern uint8_t cmd_buf[CMD_BUF_SIZE];
extern volatile uint8_t ep1_data_ready;

/**
 * @brief  Process a received EP1 command buffer
 *         Parses buf[0]==0x81, dispatches on buf[1] group
 *         Writes response into cmd_buf with prefix 0x82
 * @param  len  received data length
 */
void cmd_parser_process(uint8_t *buf, uint8_t len);

/* Session state variables (set by commands) */
extern uint8_t chip_variant;        /* target chip family byte */
extern uint8_t mode_flags;          /* bit0=single-wire, bit1=SDI */
extern uint8_t sdi_fwd_enable;      /* SDI printf forwarding flag */
extern uint8_t link_speed;          /* 0=fast, 1=slow, 2=medium */
extern uint8_t session_active;      /* attach done flag */

#endif /* __CMD_PARSER_H__ */
