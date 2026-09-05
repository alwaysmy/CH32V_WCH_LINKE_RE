/**
 * @file    sdi_printf.h
 * @brief   SDI printf 转发 — 轮询目标 DMDATA0/1 → CDC (对应官方 sub_17902)
 */

#ifndef __SDI_PRINTF_H__
#define __SDI_PRINTF_H__

#include "config.h"

void     sdi_printf_set_enable(uint8_t enable);
uint8_t  sdi_is_enabled(void);
void     sdi_printf_poll(void);

/* CDC 输出环形缓冲 (main 的 EP1 IN 泵消费) */
int      sdi_ring_get(uint8_t *byte);
uint16_t sdi_ring_count(void);

#endif
