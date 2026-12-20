/**
 * @file    dmi_frame.c
 * @brief   DMI 访问封装层 — NACK 原帧重发 ~201 次 (官方 0x800C39E 行为)
 *
 * 官方校验器 (反汇编确证): resp[5]==0 → 成功; 否则用同一 7 字节请求重发,
 * 计数 s3=0xC8, 耗尽返回 0xFF。豁免族(0x8E/&0x7F==0x4E/0x0F/... )跳过校验,
 * 自研固件统一走校验 (更严不更松)。
 */

#include "dmi_frame.h"
#include "wire_phy.h"

int dmi_write_retry(uint8_t addr, uint32_t v, uint8_t *dmistat)
{
    int i;
    for (i = 0; i < (int)DMI_RETRY_MAX; i++) {
        if (dmi_write(addr, v) == WIRE_ACK) {
            if (dmistat) *dmistat = 0;
            return 0;
        }
    }
    if (dmistat) *dmistat = 3;
    return -1;
}

int dmi_read_retry(uint8_t addr, uint32_t *v, uint8_t *dmistat)
{
    int i;
    for (i = 0; i < (int)DMI_RETRY_MAX; i++) {
        if (dmi_read(addr, v) == WIRE_ACK) {
            if (dmistat) *dmistat = 0;
            return 0;
        }
    }
    if (dmistat) *dmistat = 3;
    return -1;
}

volatile uint8_t g_dmi_mem_mode = DMI_MEM_MODE_DEFAULT;

int dmi_wait_abstract_done(uint32_t timeout_ms)
{
    tim_timeout_t tout;
    uint32_t acs = 0;

    tim_timeout_start_ms(&tout, timeout_ms);
    while (1) {
        if (dmi_read_retry(DMI_ABSTRACTCS, &acs, 0) != 0) return -1;
        if ((acs & (1uL << 12)) == 0uL) {                /* busy == 0 */
            if (((acs >> 8) & 0x7uL) != 0uL) {           /* cmderr != 0 */
                (void)dmi_write_retry(DMI_ABSTRACTCS, 0x00000700uL, 0);
                return -1;
            }
            return 0;
        }
        if (tim_timeout_expired(&tout)) return -1;
    }
}

int dmi_abstract_cmd(uint32_t cmd, uint32_t arg0)
{
    if (dmi_write_retry(DMI_DATA0, arg0, 0) != 0) return -1;
    if (dmi_write_retry(DMI_COMMAND, cmd, 0) != 0) return -1;
    return dmi_wait_abstract_done(20uL);
}

int dmi_write_gpr(uint8_t regno, uint32_t val)
{
    if (dmi_write_retry(DMI_DATA0, val, 0) != 0) return -1;
    if (dmi_write_retry(DMI_COMMAND, DMI_CMD_WRITE_GPR(regno), 0) != 0) return -1;
    return dmi_wait_abstract_done(20uL);
}

int dmi_read_gpr(uint8_t regno, uint32_t *val)
{
    if (dmi_write_retry(DMI_COMMAND, DMI_CMD_READ_GPR(regno), 0) != 0) return -1;
    if (dmi_wait_abstract_done(20uL) != 0) return -1;
    return dmi_read_retry(DMI_DATA0, val, 0);
}

int dmi_write_csr(uint16_t csr, uint32_t val)
{
    if (dmi_write_retry(DMI_DATA0, val, 0) != 0) return -1;
    if (dmi_write_retry(DMI_COMMAND, DMI_CMD_WRITE_CSR(csr), 0) != 0) return -1;
    return dmi_wait_abstract_done(20uL);
}

int dmi_read_csr(uint16_t csr, uint32_t *val)
{
    if (dmi_write_retry(DMI_COMMAND, DMI_CMD_READ_CSR(csr), 0) != 0) return -1;
    if (dmi_wait_abstract_done(20uL) != 0) return -1;
    return dmi_read_retry(DMI_DATA0, val, 0);
}

/* Route A: RISC-V Debug Spec Access Memory (cmdtype=2: 0x02200000 / 0x02220000) */
int dmi_target_mem_read32_spec(uint32_t addr, uint32_t *v)
{
    if (dmi_write_retry(DMI_DATA0, addr, 0) != 0) return -1;
    if (dmi_write_retry(DMI_COMMAND, DMI_AM_READ32, 0) != 0) return -1;
    if (dmi_wait_abstract_done(20uL) != 0) return -1;
    return dmi_read_retry(DMI_DATA0, v, 0);
}

int dmi_target_mem_write32_spec(uint32_t addr, uint32_t v)
{
    if (dmi_write_retry(DMI_DATA0, addr, 0) != 0) return -1;
    if (dmi_write_retry(DMI_DATA1, v, 0) != 0) return -1;
    if (dmi_write_retry(DMI_COMMAND, DMI_AM_WRITE32, 0) != 0) return -1;
    return dmi_wait_abstract_done(20uL);
}

/* Route B: GPR + Progbuf (minichlink.c:1327/1983 实证编码, 匹配官方 Access Register 族)
 *   Read : PROGBUF0 = 0x90024000 (c.lw x8, 0(x8); c.ebreak)
 *   Write: PROGBUF0 = 0x9002C080 (c.sw x8, 0(x9); c.ebreak) */
int dmi_target_mem_read32_progbuf(uint32_t addr, uint32_t *v)
{
    if (dmi_write_retry(DMI_ABSTRACTAUTO, 0uL, 0) != 0) return -1;
    if (dmi_write_retry(DMI_PROGBUF0, 0x90024000uL, 0) != 0) return -1;
    if (dmi_write_retry(DMI_DATA0, addr, 0) != 0) return -1;
    if (dmi_write_retry(DMI_COMMAND, DMI_CMD_WRITE_GPR_EXEC(8u), 0) != 0) return -1;
    if (dmi_wait_abstract_done(20uL) != 0) return -1;
    return dmi_read_gpr(8u, v);
}

int dmi_target_mem_write32_progbuf(uint32_t addr, uint32_t v)
{
    if (dmi_write_retry(DMI_ABSTRACTAUTO, 0uL, 0) != 0) return -1;
    if (dmi_write_retry(DMI_PROGBUF0, 0x9002C080uL, 0) != 0) return -1;
    if (dmi_write_gpr(9u, addr) != 0) return -1;
    if (dmi_write_retry(DMI_DATA0, v, 0) != 0) return -1;
    if (dmi_write_retry(DMI_COMMAND, DMI_CMD_WRITE_GPR_EXEC(8u), 0) != 0) return -1;
    return dmi_wait_abstract_done(20uL);
}

int dmi_target_mem_read32(uint32_t addr, uint32_t *v)
{
    if (g_dmi_mem_mode == DMI_MEM_MODE_SPEC) {
        return dmi_target_mem_read32_spec(addr, v);
    }
    return dmi_target_mem_read32_progbuf(addr, v);
}

int dmi_target_mem_write32(uint32_t addr, uint32_t v)
{
    if (g_dmi_mem_mode == DMI_MEM_MODE_SPEC) {
        return dmi_target_mem_write32_spec(addr, v);
    }
    return dmi_target_mem_write32_progbuf(addr, v);
}

/* 16-bit halfword write via Progbuf (sh x8, 0(x9); ebreak) — required for Option Bytes OBPG */
int dmi_target_mem_write16(uint32_t addr, uint16_t v)
{
    if (dmi_write_retry(DMI_ABSTRACTAUTO, 0uL, 0) != 0) return -1;
    if (dmi_write_retry(DMI_PROGBUF0, 0x00849023uL, 0) != 0) return -1;
    if (dmi_write_retry(DMI_PROGBUF1, 0x00100073uL, 0) != 0) return -1;
    if (dmi_write_gpr(9u, addr) != 0) return -1;
    if (dmi_write_retry(DMI_DATA0, (uint32_t)v, 0) != 0) return -1;
    if (dmi_write_retry(DMI_COMMAND, DMI_CMD_WRITE_GPR_EXEC(8u), 0) != 0) return -1;
    return dmi_wait_abstract_done(20uL);
}

/* 确定性字间间隙 (~2.0 us @144MHz, 无 TIM2 相位抖动): 保证 8 MHz HSI 目标完成 4 条 PROGBUF 指令 */
static inline void dmi_gear0_progbuf_gap(void)
{
    uint32_t n = 96uL;
    while (n--) {
        __asm__ volatile ("nop");
    }
}

/* 获取目标 Debug Module 的 DATA0 内存映射地址 (来自 HARTINFO[11:0], 如 V307=0xE0000380) */
static uint32_t s_cached_data0_maddr = 0uL;

void dmi_invalidate_cache(void)
{
    s_cached_data0_maddr = 0uL;
}

static uint32_t dmi_get_data0_maddr(void)
{
    uint32_t hi = 0uL;
    int tries;

    if (s_cached_data0_maddr != 0uL) {
        return s_cached_data0_maddr;
    }
    for (tries = 0; tries < 3; tries++) {
        if (dmi_read_retry(0x12u, &hi, 0) == 0 &&
            hi != 0xFFFFFFFFuL &&
            (hi & (1uL << 16)) != 0uL &&
            (hi & 3uL) == 0uL &&
            (hi & 0x000007FFuL) != 0uL) {
            s_cached_data0_maddr = 0xE0000000uL | (hi & 0x000007FFuL);
            return s_cached_data0_maddr;
        }
    }
    return 0uL;
}

/* 高速块写 (minichlink WRSQ 实证编码):
 *   x10 = data0_maddr, x9 = dst_addr
 *   PROGBUF0 = c.lw x8,0(x10); c.sw x8,0(x9)   (0xC0804100)
 *   PROGBUF1 = c.addi x9,4;    c.ebreak        (0x90020491)
 * 开启 ABSTRACTAUTO=1 后每字仅 1 帧 DMI (原单字路径 8 帧/字) */
int dmi_target_mem_write_block(uint32_t addr, const uint8_t *src, uint32_t len)
{
    uint32_t nwords = len >> 2;
    uint32_t i, data0_maddr;

    if (len == 0uL) return 0;
    data0_maddr = (g_dmi_mem_mode == DMI_MEM_MODE_PROGBUF &&
                   (addr & 3uL) == 0uL && (len & 3uL) == 0uL && nwords >= 2uL)
                  ? dmi_get_data0_maddr() : 0uL;
    if (data0_maddr == 0uL) {
        for (i = 0uL; i < len; i += 4uL) {
            uint32_t w = (uint32_t)src[i];
            if (i + 1uL < len) w |= ((uint32_t)src[i + 1uL] << 8);
            if (i + 2uL < len) w |= ((uint32_t)src[i + 2uL] << 16);
            if (i + 3uL < len) w |= ((uint32_t)src[i + 3uL] << 24);
            if (dmi_target_mem_write32(addr + i, w) != 0) return -1;
        }
        return 0;
    }

    if (wire_get_speed() == WIRE_SPD_GEAR0 && g_wire_sample_phase == 0u &&
        nwords >= 4uL && (nwords & 1uL) == 0uL) {
        /* 双字 PROGBUF (DATA0+DATA1):
         *   PROGBUF0 = c.lw x8,0(x10); c.lw x11,0(x12)  (0x420C4100)
         *   PROGBUF1 = c.sw x8,0(x9);  c.sw x11,4(x9)   (0xC0CCC080)
         *   PROGBUF2 = c.addi x9,8;    c.ebreak         (0x900204A1) */
        uint32_t w0 = (uint32_t)src[0] | ((uint32_t)src[1] << 8)
                    | ((uint32_t)src[2] << 16) | ((uint32_t)src[3] << 24);
        uint32_t w1 = (uint32_t)src[4] | ((uint32_t)src[5] << 8)
                    | ((uint32_t)src[6] << 16) | ((uint32_t)src[7] << 24);

        if (dmi_write_retry(DMI_ABSTRACTAUTO, 0uL, 0) != 0) return -1;
        if (dmi_write_retry(DMI_PROGBUF0, 0x420C4100uL, 0) != 0) return -1;
        if (dmi_write_retry(DMI_PROGBUF1, 0xC0CCC080uL, 0) != 0) return -1;
        if (dmi_write_retry(DMI_PROGBUF2, 0x900204A1uL, 0) != 0) return -1;
        if (dmi_write_gpr(10u, data0_maddr) != 0) return -1;
        if (dmi_write_gpr(12u, data0_maddr + 4uL) != 0) return -1;
        if (dmi_write_gpr(9u, addr) != 0) return -1;

        if (dmi_write_retry(DMI_DATA1, w1, 0) != 0) return -1;
        if (dmi_write_retry(DMI_DATA0, w0, 0) != 0) return -1;
        if (dmi_write_retry(DMI_COMMAND, 0x00240000uL, 0) != 0) return -1;
        if (dmi_wait_abstract_done(20uL) != 0) return -1;

        if (dmi_write_retry(DMI_ABSTRACTAUTO, 1uL, 0) != 0) return -1;
        if (wire_write_data01_burst(src + 8uL, (nwords >> 1) - 1uL) != 0) {
            (void)dmi_wait_abstract_done(20uL);
            (void)dmi_write_retry(DMI_ABSTRACTAUTO, 0uL, 0);
            return -1;
        }
        if (dmi_wait_abstract_done(20uL) != 0) {
            (void)dmi_write_retry(DMI_ABSTRACTAUTO, 0uL, 0);
            return -1;
        }
        return dmi_write_retry(DMI_ABSTRACTAUTO, 0uL, 0);
    }

    if (dmi_write_retry(DMI_ABSTRACTAUTO, 0uL, 0) != 0) return -1;
    if (dmi_write_retry(DMI_PROGBUF0, 0xC0804100uL, 0) != 0) return -1;
    if (dmi_write_retry(DMI_PROGBUF1, 0x90020491uL, 0) != 0) return -1;
    if (dmi_write_gpr(10u, data0_maddr) != 0) return -1;
    if (dmi_write_gpr(9u, addr) != 0) return -1;

    {
        uint32_t w0 = (uint32_t)src[0] | ((uint32_t)src[1] << 8)
                    | ((uint32_t)src[2] << 16) | ((uint32_t)src[3] << 24);
        if (dmi_write_retry(DMI_DATA0, w0, 0) != 0) return -1;
        if (dmi_write_retry(DMI_COMMAND, 0x00240000uL, 0) != 0) return -1;
        if (dmi_wait_abstract_done(20uL) != 0) return -1;
    }

    if (dmi_write_retry(DMI_ABSTRACTAUTO, 1uL, 0) != 0) return -1;
    for (i = 1uL; i < nwords; i++) {
        uint32_t off = i << 2;
        uint32_t w = (uint32_t)src[off]
                   | ((uint32_t)src[off + 1uL] << 8)
                   | ((uint32_t)src[off + 2uL] << 16)
                   | ((uint32_t)src[off + 3uL] << 24);
        if (dmi_write_retry(DMI_DATA0, w, 0) != 0) {
            (void)dmi_wait_abstract_done(20uL);
            (void)dmi_write_retry(DMI_ABSTRACTAUTO, 0uL, 0);
            return -1;
        }
        /* 给 8 MHz HSI 目标预留 ~1.1 us 完成 PROGBUF 执行, 避免 ABSTRACTCS.cmderr=1 */
        if (wire_get_speed() == WIRE_SPD_GEAR0) {
            dmi_gear0_progbuf_gap();
        }
    }
    if (dmi_wait_abstract_done(20uL) != 0) {
        (void)dmi_write_retry(DMI_ABSTRACTAUTO, 0uL, 0);
        return -1;
    }
    return dmi_write_retry(DMI_ABSTRACTAUTO, 0uL, 0);
}

/* 高速块读 (minichlink RDSQ 实证编码):
 *   x10 = data0_maddr, x9 = src_addr
 *   PROGBUF0 = c.lw x8,0(x9);  c.addi x9,4     (0x04914080)
 *   PROGBUF1 = c.sw x8,0(x10); c.ebreak        (0x9002C100)
 * 开启 ABSTRACTAUTO=1 后每字仅 1 帧 DMI, 末字前等 busy==0 再关 AUTO 避免 cmderr=1 */
int dmi_target_mem_read_block(uint32_t addr, uint8_t *dst, uint32_t len)
{
    uint32_t nwords = len >> 2;
    uint32_t i, w = 0uL, data0_maddr;

    if (len == 0uL) return 0;
    data0_maddr = (g_dmi_mem_mode == DMI_MEM_MODE_PROGBUF &&
                   (addr & 3uL) == 0uL && (len & 3uL) == 0uL && nwords >= 2uL)
                  ? dmi_get_data0_maddr() : 0uL;
    if (data0_maddr == 0uL) {
        for (i = 0uL; i < len; i += 4uL) {
            if (dmi_target_mem_read32(addr + i, &w) != 0) return -1;
            dst[i] = (uint8_t)w;
            if (i + 1uL < len) dst[i + 1uL] = (uint8_t)(w >> 8);
            if (i + 2uL < len) dst[i + 2uL] = (uint8_t)(w >> 16);
            if (i + 3uL < len) dst[i + 3uL] = (uint8_t)(w >> 24);
        }
        return 0;
    }

    if (wire_get_speed() == WIRE_SPD_GEAR0 && g_wire_sample_phase == 0u &&
        nwords >= 4uL && (nwords & 1uL) == 0uL) {
        /* 双字 PROGBUF (DATA0+DATA1, ABSTRACTAUTO=1 仅 DATA0 触发下一对):
         *   PROGBUF0 = c.lw x8,0(x9);  c.lw x11,4(x9)   (0x40CC4080)
         *   PROGBUF1 = c.sw x8,0(x10); c.sw x11,0(x12)  (0xC20CC100)
         *   PROGBUF2 = c.addi x9,8;    c.ebreak         (0x900204A1) */
        uint32_t w0 = 0uL, w1 = 0uL;
        uint32_t last_off = (nwords - 2uL) << 2;

        if (dmi_write_retry(DMI_ABSTRACTAUTO, 0uL, 0) != 0) return -1;
        if (dmi_write_retry(DMI_PROGBUF0, 0x40CC4080uL, 0) != 0) return -1;
        if (dmi_write_retry(DMI_PROGBUF1, 0xC20CC100uL, 0) != 0) return -1;
        if (dmi_write_retry(DMI_PROGBUF2, 0x900204A1uL, 0) != 0) return -1;
        if (dmi_write_gpr(10u, data0_maddr) != 0) return -1;
        if (dmi_write_gpr(12u, data0_maddr + 4uL) != 0) return -1;
        if (dmi_write_gpr(9u, addr) != 0) return -1;

        if (dmi_write_retry(DMI_COMMAND, 0x00240000uL, 0) != 0) return -1;
        if (dmi_wait_abstract_done(20uL) != 0) return -1;

        if (dmi_write_retry(DMI_ABSTRACTAUTO, 1uL, 0) != 0) return -1;
        if (wire_read_data01_burst(dst, (nwords >> 1) - 1uL) != 0) {
            (void)dmi_wait_abstract_done(20uL);
            (void)dmi_write_retry(DMI_ABSTRACTAUTO, 0uL, 0);
            return -1;
        }
        if (dmi_wait_abstract_done(20uL) != 0) {
            (void)dmi_write_retry(DMI_ABSTRACTAUTO, 0uL, 0);
            return -1;
        }
        if (dmi_write_retry(DMI_ABSTRACTAUTO, 0uL, 0) != 0) return -1;

        if (dmi_read_retry(DMI_DATA1, &w1, 0) != 0) return -1;
        if (dmi_read_retry(DMI_DATA0, &w0, 0) != 0) return -1;
        dst[last_off]       = (uint8_t)w0;
        dst[last_off + 1uL] = (uint8_t)(w0 >> 8);
        dst[last_off + 2uL] = (uint8_t)(w0 >> 16);
        dst[last_off + 3uL] = (uint8_t)(w0 >> 24);
        dst[last_off + 4uL] = (uint8_t)w1;
        dst[last_off + 5uL] = (uint8_t)(w1 >> 8);
        dst[last_off + 6uL] = (uint8_t)(w1 >> 16);
        dst[last_off + 7uL] = (uint8_t)(w1 >> 24);
        return 0;
    }

    if (dmi_write_retry(DMI_ABSTRACTAUTO, 0uL, 0) != 0) return -1;
    if (dmi_write_retry(DMI_PROGBUF0, 0x04914080uL, 0) != 0) return -1;
    if (dmi_write_retry(DMI_PROGBUF1, 0x9002C100uL, 0) != 0) return -1;
    if (dmi_write_gpr(10u, data0_maddr) != 0) return -1;
    if (dmi_write_gpr(9u, addr) != 0) return -1;

    /* 触发首字读入 DATA0 (postexec=1, transfer=0) */
    if (dmi_write_retry(DMI_COMMAND, 0x00240000uL, 0) != 0) return -1;
    if (dmi_wait_abstract_done(20uL) != 0) return -1;

    if (dmi_write_retry(DMI_ABSTRACTAUTO, 1uL, 0) != 0) return -1;
    for (i = 0uL; i < nwords - 1uL; i++) {
        uint32_t off = i << 2;
        if (dmi_read_retry(DMI_DATA0, &w, 0) != 0) {
            (void)dmi_wait_abstract_done(20uL);
            (void)dmi_write_retry(DMI_ABSTRACTAUTO, 0uL, 0);
            return -1;
        }
        dst[off]       = (uint8_t)w;
        dst[off + 1uL] = (uint8_t)(w >> 8);
        dst[off + 2uL] = (uint8_t)(w >> 16);
        dst[off + 3uL] = (uint8_t)(w >> 24);
        /* 给 8 MHz HSI 目标预留 ~1.1 us 完成 PROGBUF 预取, 避免 ABSTRACTCS.cmderr=1 */
        if (wire_get_speed() == WIRE_SPD_GEAR0) {
            dmi_gear0_progbuf_gap();
        }
    }
    /* 先等末次自动触发的 PROGBUF 执行完毕, 再关 ABSTRACTAUTO (避免 cmderr=1 busy) */
    if (dmi_wait_abstract_done(20uL) != 0) {
        (void)dmi_write_retry(DMI_ABSTRACTAUTO, 0uL, 0);
        return -1;
    }
    if (dmi_write_retry(DMI_ABSTRACTAUTO, 0uL, 0) != 0) return -1;

    /* 读末字 w[nwords-1] (关闭 AUTO 后读 DATA0, 不再触发多一次预取) */
    if (dmi_read_retry(DMI_DATA0, &w, 0) != 0) return -1;
    {
        uint32_t off = (nwords - 1uL) << 2;
        dst[off]       = (uint8_t)w;
        dst[off + 1uL] = (uint8_t)(w >> 8);
        dst[off + 2uL] = (uint8_t)(w >> 16);
        dst[off + 3uL] = (uint8_t)(w >> 24);
    }
    return 0;
}

int dmi_read_stream_begin(uint32_t addr)
{
    uint32_t data0_maddr;

    if (g_dmi_mem_mode != DMI_MEM_MODE_PROGBUF || (addr & 3uL) != 0uL) return -1;
    data0_maddr = dmi_get_data0_maddr();
    if (data0_maddr == 0uL) return -1;

    if (dmi_write_retry(DMI_ABSTRACTAUTO, 0uL, 0) != 0) return -1;
    if (dmi_write_retry(DMI_PROGBUF0, 0x40CC4080uL, 0) != 0) return -1;
    if (dmi_write_retry(DMI_PROGBUF1, 0xC20CC100uL, 0) != 0) return -1;
    if (dmi_write_retry(DMI_PROGBUF2, 0x900204A1uL, 0) != 0) return -1;
    if (dmi_write_gpr(10u, data0_maddr) != 0) return -1;
    if (dmi_write_gpr(12u, data0_maddr + 4uL) != 0) return -1;
    if (dmi_write_gpr(9u, addr) != 0) return -1;

    if (dmi_write_retry(DMI_COMMAND, 0x00240000uL, 0) != 0) return -1;
    if (dmi_wait_abstract_done(20uL) != 0) return -1;
    return dmi_write_retry(DMI_ABSTRACTAUTO, 1uL, 0);
}

int dmi_read_stream_end(uint8_t last8[8])
{
    uint32_t w0 = 0uL, w1 = 0uL;

    if (dmi_wait_abstract_done(20uL) != 0) {
        (void)dmi_write_retry(DMI_ABSTRACTAUTO, 0uL, 0);
        return -1;
    }
    if (dmi_write_retry(DMI_ABSTRACTAUTO, 0uL, 0) != 0) return -1;
    if (dmi_read_retry(DMI_DATA1, &w1, 0) != 0) return -1;
    if (dmi_read_retry(DMI_DATA0, &w0, 0) != 0) return -1;

    last8[0] = (uint8_t)w0;
    last8[1] = (uint8_t)(w0 >> 8);
    last8[2] = (uint8_t)(w0 >> 16);
    last8[3] = (uint8_t)(w0 >> 24);
    last8[4] = (uint8_t)w1;
    last8[5] = (uint8_t)(w1 >> 8);
    last8[6] = (uint8_t)(w1 >> 16);
    last8[7] = (uint8_t)(w1 >> 24);
    return 0;
}

void dmi_read_stream_abort(void)
{
    (void)dmi_wait_abstract_done(10uL);
    (void)dmi_write_retry(DMI_ABSTRACTAUTO, 0uL, 0);
}

/* 安全将 CH32V30x 目标从默认 8MHz HSI 提频至 72MHz HSI-PLL (不依赖外部晶振):
 * 仅在当前为 HSI 直驱 (SWS==0) 时执行; 已处于高频 PLL 则直接返回 0; 失败回滚原寄存器并回退保守时序 */
int dmi_boost_target_hsi_pll_72m(void)
{
    const uint32_t RCC_CTLR  = 0x40021000uL;
    const uint32_t RCC_CFGR0 = 0x40021004uL;
    const uint32_t EXTEN_CTR = 0x40023800uL;
    uint8_t saved_gear = wire_get_speed();
    uint32_t ctlr = 0uL, cfgr0 = 0uL, exten = 0uL, cur_ctlr = 0uL, new_cfgr0;
    uint32_t sws;
    uint8_t dirty = 0u;
    tim_timeout_t tout;
    int rc = -1;

    wire_set_speed(WIRE_SPD_GEAR1);
    if (dmi_target_mem_read32(RCC_CFGR0, &cfgr0) != 0 || cfgr0 == 0xFFFFFFFFuL) goto done;
    sws = cfgr0 & 0x0CuL;
    if (sws == 0x08uL) {
        /* 已处于 PLL 模式: 仅当倍频系数 >= x9 (PLLMUL>=7 或 0=x18) 时才允许启用 72M turbo */
        uint32_t mul = (cfgr0 >> 18) & 0x0FuL;
        if (mul == 0uL || mul >= 7uL) rc = 0;
        goto done;
    }
    if (sws != 0x00uL) {
        /* 目标运行在 HSE 直驱等非 HSI 状态, 不篡改用户时钟, 保守返回 -1 */
        goto done;
    }
    if (dmi_target_mem_read32(RCC_CTLR, &ctlr) != 0 || ctlr == 0xFFFFFFFFuL || (ctlr & 0x03uL) != 0x03uL) goto done;
    if (dmi_target_mem_read32(EXTEN_CTR, &exten) != 0 || exten == 0xFFFFFFFFuL) goto done;

    /* 1. 确保 PLL 关闭并等待 PLLRDY 清零后再重配倍频 */
    dirty = 1u;
    if (dmi_target_mem_write32(RCC_CTLR, ctlr & ~(1uL << 24)) != 0) goto rollback;
    tim_timeout_start_ms(&tout, 10uL);
    while (1) {
        if (dmi_target_mem_read32(RCC_CTLR, &cur_ctlr) != 0) goto rollback;
        if ((cur_ctlr & (1uL << 25)) == 0uL) break;
        if (tim_timeout_expired(&tout)) goto rollback;
    }
    /* 2. EXTEN_CTR.HSIPRE=1 (bit4: HSI 不分频, 8MHz 直接入 PLL) */
    if (dmi_target_mem_write32(EXTEN_CTR, exten | (1uL << 4)) != 0) goto rollback;
    /* 3. PLLMUL=x9 (7<<18 = 72MHz), PLLSRC=0(HSI), PPRE1=/2 (4<<8 = 36MHz) */
    new_cfgr0 = (cfgr0 & ~((0xFuL << 18) | (1uL << 16) | (7uL << 8) | 0x3uL))
              | (7uL << 18) | (4uL << 8);
    if (dmi_target_mem_write32(RCC_CFGR0, new_cfgr0) != 0) goto rollback;
    /* 4. 使能 PLLON 并等待 PLLRDY (bit25) */
    if (dmi_target_mem_write32(RCC_CTLR, ctlr | (1uL << 24)) != 0) goto rollback;
    tim_timeout_start_ms(&tout, 20uL);
    while (1) {
        if (dmi_target_mem_read32(RCC_CTLR, &cur_ctlr) != 0) goto rollback;
        if ((cur_ctlr & (1uL << 25)) != 0uL) break;
        if (tim_timeout_expired(&tout)) goto rollback;
    }
    /* 5. 切换 SYSCLK 到 PLL (SW=10) 并确认 SWS==10 */
    if (dmi_target_mem_write32(RCC_CFGR0, new_cfgr0 | 0x2uL) != 0) goto rollback;
    tim_timeout_start_ms(&tout, 10uL);
    while (1) {
        if (dmi_target_mem_read32(RCC_CFGR0, &cur_ctlr) != 0) goto rollback;
        if ((cur_ctlr & 0x0CuL) == 0x08uL) { rc = 0; dirty = 0u; break; }
        if (tim_timeout_expired(&tout)) goto rollback;
    }

rollback:
    if (dirty && rc != 0) {
        (void)dmi_target_mem_write32(RCC_CFGR0, cfgr0);
        (void)dmi_target_mem_write32(RCC_CTLR, ctlr);
        (void)dmi_target_mem_write32(EXTEN_CTR, exten);
    }

done:
    wire_set_speed(saved_gear);
    return rc;
}

int dmi_halt_target(void)
{
    tim_timeout_t tout;
    uint32_t st = 0;
    uint8_t halted = 0u;

    if (dmi_write_retry(DMI_DMCONTROL, 0x80000001uL, 0) != 0) return -1;
    tim_timeout_start_ms(&tout, 50u);
    while (!tim_timeout_expired(&tout)) {
        if (dmi_read_retry(DMI_DMSTATUS, &st, 0) == 0 && (st & (1uL << 9)) != 0uL) {
            halted = 1u;
            break;
        }
    }
    if (!halted) return -1;
    /* 清残留 ABSTRACTAUTO / cmderr 并执行 null read x0 (minichlink V307 兼容修复) */
    (void)dmi_write_retry(DMI_ABSTRACTAUTO, 0uL, 0);
    (void)dmi_write_retry(DMI_ABSTRACTCS, 0x00000700uL, 0);
    (void)dmi_write_retry(DMI_COMMAND, 0x00221000uL, 0);
    (void)dmi_wait_abstract_done(10uL);
    return 0;
}

int dmi_resume_target(void)
{
    tim_timeout_t tout;
    uint32_t st = 0;
    uint8_t acked = 0u;

    /* RISC-V Debug Spec §3.14.2: 置 resumereq -> 等 allresumeack(bit17) -> 清 resumereq */
    if (dmi_write_retry(DMI_DMCONTROL, 0x40000001uL, 0) != 0) return -1;
    tim_timeout_start_ms(&tout, 20u);
    while (!tim_timeout_expired(&tout)) {
        if (dmi_read_retry(DMI_DMSTATUS, &st, 0) == 0 && (st & (1uL << 17)) != 0uL) {
            acked = 1u;
            break;
        }
    }
    if (dmi_write_retry(DMI_DMCONTROL, 0x00000001uL, 0) != 0) return -1;
    return acked ? 0 : -1;
}

int dmi_ndmreset_pulse(void)
{
    /* 官方 0x0B-01 两线复位序列: ndmreset=1 → 延时 → 释放 */
    if (dmi_write_retry(DMI_DMCONTROL, 0x00000003uL, 0) != 0) return -1;
    Delay_Ms(10);
    return dmi_write_retry(DMI_DMCONTROL, 0x00000001uL, 0);
}

int dmi_ndmreset_halt(void)
{
    /* 官方 0x0B-02 复位并停核: haltreq+ndmreset=1 → 延时 → 释放 ndmreset 保持 halt */
    if (dmi_write_retry(DMI_DMCONTROL, 0x80000003uL, 0) != 0) return -1;
    Delay_Ms(10);
    return dmi_halt_target();
}
