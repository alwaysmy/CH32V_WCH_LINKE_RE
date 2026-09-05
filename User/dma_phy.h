/**
 * @file    dma_phy.h
 * @brief   单线 (1-wire) 物理层 — PA7 + TIM3_CH2 PWM + DMA1_CH3 槽帧
 *
 * 依据: kimi_workspace\fw_wire_1w\单线协议规格书.md (07-25 勘误后版)。
 * 官方为 PA9+TIM1_CH2+DMA1_CH5; 自研板单线复用 PA7 (TIM3_CH2 默认映射),
 * 槽宽经 PSC 归一到与官方相同的 1.125us 拍。
 */

#ifndef __DMA_PHY_H__
#define __DMA_PHY_H__

#include "config.h"

int     sdio_init(void);                 /* GPIO+TIM3(PWM)+TIM4(RX tick)+DMA1 时钟与配置 */
int     sdio_xfer_write(uint8_t addr, uint32_t data);        /* 写帧 45 槽, 无线上应答 */
int     sdio_xfer_read(uint8_t addr, uint32_t *data);        /* 读帧 12 槽 + 开漏读 32bit */
int     sdio_activate(void);             /* 魔数 0x5AA50400→0x7E/0x7D + 读回校验, 60 次 */

#endif
