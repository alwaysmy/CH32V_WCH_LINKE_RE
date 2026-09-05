/**
 * @file    wire_phy.h
 * @brief   WCH two-wire debug physical layer (PA7=SDIO, PA5=SCLK, PA6=pullup)
 *
 * 帧格式 (官方 sub_5A60 逆向确证, 线协议规格书 §2-§4):
 *   START(读写变体) | {addr[6:0],RW}8bit+偶校验 | TURN1(5拍,拍2采样ACK) |
 *   写: 32bit数据+偶校验 / 读: 目标发32bit+校验(采样丢弃) | TURN2 | STOP
 *   MSB 优先。返回 0=ACK, 非0=NACK/错误 (上层按官方重发 ~201 次)。
 */

#ifndef __WIRE_PHY_H__
#define __WIRE_PHY_H__

#include "config.h"

/* 返回码: 0=ACK(成功) 1=NACK -1=参数/内部错误 (与官方 resp[5] 语义对齐) */
#define WIRE_ACK                0
#define WIRE_NACK               1
#define WIRE_ERR                (-1)

void    wire_init(void);                        /* GPIO + tick 定时器 */
void    wire_session_reset(void);               /* 0x0D-01 的两线初始化 (引脚+空闲态) */
void    wire_set_speed(uint8_t gear);           /* 0/1/2/3, attach 默认 1 */
uint8_t wire_get_speed(void);
void    wire_delay_ticks(uint32_t ticks);       /* TIM2 tick 延时 (1 tick=1.125us) */
void    wire_pullup_assist(uint8_t on);         /* PA6 1K 上拉辅助 (attach 后静态为 on) */

int     wire_xfer(uint8_t addr, uint8_t op, uint32_t *data); /* op: 1读 2写, 返回 WIRE_ACK/NACK */
int     dmi_write(uint8_t addr, uint32_t v);
int     dmi_read(uint8_t addr, uint32_t *v);

int     wire_attach_verify(void);               /* 魔术字+100空时钟+读回0x5AA5, 60次 */
void    wire_idle_clocks(uint32_t n);           /* n 个空时钟 (PA13=1) */

/* 调试旋钮: 采样相位 (0=升沿即采样[官方], 1/2/3=高电平 1/4 1/2 3/4 处)。
 * 布线长/边沿慢时可试 2; 量产/兼容默认必须 0 */
extern uint8_t g_wire_sample_phase;

#endif
