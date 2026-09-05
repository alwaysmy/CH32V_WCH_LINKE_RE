/**
 * @file    dap_handler.h
 * @brief   CMSIS-DAP v1 处理器 (EP2, WinUSB 接口 0)
 */

#ifndef __DAP_HANDLER_H__
#define __DAP_HANDLER_H__

#include "config.h"

void dap_process(const uint8_t *req, uint8_t req_len, uint8_t *resp, uint8_t *resp_len);

#endif
