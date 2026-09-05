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

int dmi_abstract_cmd(uint32_t cmd, uint32_t arg0)
{
    if (dmi_write_retry(DMI_DATA0, arg0, 0) != 0) return -1;
    if (dmi_write_retry(DMI_COMMAND, cmd, 0) != 0) return -1;
    return 0;
}

int dmi_target_mem_read32(uint32_t addr, uint32_t *v)
{
    if (dmi_write_retry(DMI_DATA0, addr, 0) != 0) return -1;
    if (dmi_write_retry(DMI_COMMAND, DMI_AM_READ32, 0) != 0) return -1;
    return dmi_read_retry(DMI_DATA0, v, 0);
}

int dmi_target_mem_write32(uint32_t addr, uint32_t v)
{
    if (dmi_write_retry(DMI_DATA0, addr, 0) != 0) return -1;
    if (dmi_write_retry(DMI_DATA1, v, 0) != 0) return -1;
    return dmi_write_retry(DMI_COMMAND, DMI_AM_WRITE32, 0);
}

int dmi_halt_target(void)
{
    return dmi_write_retry(DMI_DMCONTROL, 0x80000001uL, 0);
}

int dmi_resume_target(void)
{
    return dmi_write_retry(DMI_DMCONTROL, 0x40000001uL, 0);
}

int dmi_ndmreset_pulse(void)
{
    /* 官方 0x0B-01 两线复位序列: ndmreset=1 → 延时 → 释放 */
    if (dmi_write_retry(DMI_DMCONTROL, 0x00000003uL, 0) != 0) return -1;
    Delay_Ms(10);
    return dmi_write_retry(DMI_DMCONTROL, 0x00000001uL, 0);
}
