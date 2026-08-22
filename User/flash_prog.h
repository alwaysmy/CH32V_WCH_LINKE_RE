/**
 * @file    flash_prog.h
 * @brief   Target chip Flash programming via ramcode upload
 */

#ifndef __FLASH_PROG_H__
#define __FLASH_PROG_H__

#include "config.h"

/**
 * @brief  Upload ramcode stub to target's program buffer
 * @param  stub      pointer to RV32 machine code
 * @param  words     number of 32-bit words
 * @return WIRE_OK on success
 */
int flash_upload_stub(const uint32_t *stub, int words);

/**
 * @brief  Erase target flash page(s)
 * @param  addr   flash address (must be page-aligned)
 * @param  pages  number of 4KB sectors to erase
 * @return WIRE_OK on success
 */
int flash_erase(uint32_t addr, uint32_t pages);

/**
 * @brief  Program data to target flash
 * @param  addr    destination address
 * @param  data    source data buffer
 * @param  len     length in bytes (must be multiple of 4)
 * @return WIRE_OK on success
 */
int flash_program(uint32_t addr, const uint8_t *data, uint32_t len);

#endif
