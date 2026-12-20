/**
 * @file    dmi_frame.h
 * @brief   DMI 访问封装: NACK 原帧重发 (官方 0x800C39E, s3=0xC8) + 内存访问 A/B 路线
 */

#ifndef __DMI_FRAME_H__
#define __DMI_FRAME_H__

#include "config.h"

/* 返回 0=成功; -1=重试耗尽仍 NACK。*dmistat: 0=ACK, 3=重试耗尽(EP1 0x08 应答[8]) */
int  dmi_write_retry(uint8_t addr, uint32_t v, uint8_t *dmistat);
int  dmi_read_retry(uint8_t addr, uint32_t *v, uint8_t *dmistat);

/* 轮询 abstractcs.busy==0 (带 TIM2 硬件超时), 遇 cmderr!=0 自动清零并返回 -1 */
int  dmi_wait_abstract_done(uint32_t timeout_ms);

/* 双帧抽象命令 (官方 0x800C904: data0→command, 各查一次状态) */
int  dmi_abstract_cmd(uint32_t cmd, uint32_t arg0);

/* Access Register 原语 (官方 0x00220/0x00221/0x00230/0x00231 家族, DESIGN_SPEC §0/§0.5) */
#define DMI_CMD_READ_CSR(csr)   (0x00220000uL | ((uint32_t)(csr) & 0x0FFFuL))
#define DMI_CMD_WRITE_CSR(csr)  (0x00230000uL | ((uint32_t)(csr) & 0x0FFFuL))
#define DMI_CMD_READ_GPR(reg)   (0x00221000uL | ((uint32_t)(reg) & 0x1FuL))
#define DMI_CMD_WRITE_GPR(reg)  (0x00231000uL | ((uint32_t)(reg) & 0x1FuL))
#define DMI_CMD_WRITE_GPR_EXEC(reg) (0x00271000uL | ((uint32_t)(reg) & 0x1FuL))
#define DMI_CSR_DCSR            0x07B0u
#define DMI_CSR_DPC             0x07B1u

int  dmi_write_gpr(uint8_t regno, uint32_t val);
int  dmi_read_gpr(uint8_t regno, uint32_t *val);
int  dmi_write_csr(uint16_t csr, uint32_t val);
int  dmi_read_csr(uint16_t csr, uint32_t *val);

/* 目标内存 32bit 访问 A/B 开关 (DESIGN_SPEC §0 & §0.5 上板实测裁决):
 *   DMI_MEM_MODE_SPEC    (0): 标准 RISC-V Debug Spec Access Memory (0x02200000 / 0x02220000)
 *   DMI_MEM_MODE_PROGBUF (1): GPR + Progbuf (minichlink 实证路线, 0x00271008/0x00221008/0x00231009) */
#define DMI_MEM_MODE_SPEC       0u
#define DMI_MEM_MODE_PROGBUF    1u

#ifndef DMI_MEM_MODE_DEFAULT
#define DMI_MEM_MODE_DEFAULT    DMI_MEM_MODE_PROGBUF
#endif

#define DMI_AM_READ32           0x02200000uL
#define DMI_AM_WRITE32          0x02220000uL

extern volatile uint8_t g_dmi_mem_mode;

int  dmi_target_mem_read32_spec(uint32_t addr, uint32_t *v);
int  dmi_target_mem_write32_spec(uint32_t addr, uint32_t v);
int  dmi_target_mem_read32_progbuf(uint32_t addr, uint32_t *v);
int  dmi_target_mem_write32_progbuf(uint32_t addr, uint32_t v);

int  dmi_target_mem_read32(uint32_t addr, uint32_t *v);
int  dmi_target_mem_write32(uint32_t addr, uint32_t v);
int  dmi_target_mem_write16(uint32_t addr, uint16_t v);
int  dmi_target_mem_read_block(uint32_t addr, uint8_t *dst, uint32_t len);
int  dmi_target_mem_write_block(uint32_t addr, const uint8_t *src, uint32_t len);
int  dmi_read_stream_begin(uint32_t addr);
int  dmi_read_stream_end(uint8_t last8[8]);
void dmi_read_stream_abort(void);
int  dmi_boost_target_hsi_pll_72m(void);
void dmi_invalidate_cache(void);

int  dmi_halt_target(void);      /* dmcontrol = 0x80000001 */
int  dmi_resume_target(void);    /* dmcontrol = 0x40000001 */
int  dmi_ndmreset_pulse(void);   /* ndmreset 1→0 (0x0B-01 两线复位序列) */
int  dmi_ndmreset_halt(void);    /* ndmreset+haltreq 1→0 (0x0B-02 复位并停核) */

#endif
