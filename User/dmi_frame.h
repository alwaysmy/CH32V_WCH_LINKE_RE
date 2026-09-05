/**
 * @file    dmi_frame.h
 * @brief   DMI 访问封装: NACK 原帧重发 (官方 0x800C39E, s3=0xC8) + 常用序列
 */

#ifndef __DMI_FRAME_H__
#define __DMI_FRAME_H__

#include "config.h"

/* 返回 0=成功; -1=重试耗尽仍 NACK。*dmistat: 0=ACK, 3=重试耗尽(EP1 0x08 应答[8]) */
int  dmi_write_retry(uint8_t addr, uint32_t v, uint8_t *dmistat);
int  dmi_read_retry(uint8_t addr, uint32_t *v, uint8_t *dmistat);

/* 双帧抽象命令 (官方 0x800C904: data0→command, 各查一次状态) */
int  dmi_abstract_cmd(uint32_t cmd, uint32_t arg0);

/* 目标内存 32bit 访问 — Access Memory (cmdtype=2) 编码【未上板验证】:
 *   按 RISC-V Debug Spec: [31:24]=cmdtype, [23:20]=aamsize(2=32bit), [17]=write
 *   官方命令字 0x23100000 高字节 0x23 与 spec 对不上, 上板时对照 0x800C904 复核 */
#define DMI_AM_READ32           0x02200000uL
#define DMI_AM_WRITE32          0x02220000uL
int  dmi_target_mem_read32(uint32_t addr, uint32_t *v);
int  dmi_target_mem_write32(uint32_t addr, uint32_t v);

int  dmi_halt_target(void);      /* dmcontrol = 0x80000001 */
int  dmi_resume_target(void);    /* dmcontrol = 0x40000001 */
int  dmi_ndmreset_pulse(void);   /* ndmreset 1→0 (0x0B-01 两线复位序列) */

#endif
