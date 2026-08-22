/**
 * @file    dma_phy.h
 * @brief   Single-wire DMA-driven physical layer (PA7 = TIM3_CH2)
 *
 * TX: DMA1_Ch3 writes slot-frame table to TIM3_ARR, TIM3_CH2 PWM drives PA7
 * RX: Software bit-bang in open-drain mode (no DMA for receive)
 *
 * Reversed from sub_334E (TX setup) and sub_341A (DMA engine + RX loop).
 */

#ifndef __DMA_PHY_H__
#define __DMA_PHY_H__

#include "config.h"

/**
 * @brief  Initialize single-wire mode: configure PA7 as AF, set up DMA+TIM3
 */
void sdio_init(void);

/**
 * @brief  Transmit a 32-bit payload via single-wire DMA
 *         Then switch to open-drain and read 32-bit response
 * @param  cmd       command byte (expanded into bit pattern)
 * @param  payload   32-bit data to transmit
 * @param  resp      [out] 32-bit response from target (may be NULL)
 * @return WIRE_OK on success, negative error code on failure
 */
int sdio_xfer(uint8_t cmd, uint32_t payload, uint32_t *resp);

/**
 * @brief  Send magic word sequence via single-wire (sub_3A78 equivalent)
 * @return WIRE_OK on success
 */
int sdio_activate(void);

#endif /* __DMA_PHY_H__ */
