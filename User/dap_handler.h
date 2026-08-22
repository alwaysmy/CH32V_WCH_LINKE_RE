/**
 * @file    dap_handler.h
 * @brief   CMSIS-DAP protocol handler (commands 0x00-0x1D)
 */

#ifndef __DAP_HANDLER_H__
#define __DAP_HANDLER_H__

#include "config.h"

void dap_process(uint8_t *req, uint8_t req_len, uint8_t *resp, uint8_t *resp_len);

#endif
