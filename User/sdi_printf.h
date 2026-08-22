/**
 * @file    sdi_printf.h
 * @brief   SDI printf forwarding — poll target DEBUG_DATA0/1 via DMI
 */

#ifndef __SDI_PRINTF_H__
#define __SDI_PRINTF_H__

#include "config.h"

void sdi_printf_poll(void);
void sdi_printf_set_enable(uint8_t enable);
uint8_t sdi_is_enabled(void);
int sdi_ring_get(uint8_t *byte);
uint16_t sdi_ring_count(void);

#endif
