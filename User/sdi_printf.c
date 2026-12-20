/**
 * @file    sdi_printf.c
 * @brief   SDI printf 转发 — 轮询 data0 得长度, 读 data1 得载荷, 清 data0 握手
 *
 * 官方算法 (SDI_转发链路报告 / report 06 确证):
 *   1. 读 data0 → 低字节 = 长度 (1..7)
 *   2. len==0: 无数据
 *   3. len>7: 清 data0 重试一次, 仍坏 → 自锁关转发 (官方 gp-0x794 语义)
 *   4. 1..7: data0[31:8]=bytes[0..2], data1=bytes[3..6], 入 CDC 环, 写 data0=0 握手
 * 注意: 官方自锁后需重新 ee00 (0x0D-EE-00) 恢复; 本实现一致。
 */

#include "sdi_printf.h"
#include "dmi_frame.h"
#include "wire_phy.h"

static uint8_t fwd_enabled = 0;

/* ---- CDC 输出环形缓冲 (512B + 背压, 避免主机暂停读取时丢包) ---- */
#define CDC_RING_SIZE 512u
static uint8_t  cdc_ring[CDC_RING_SIZE];
static volatile uint16_t ring_wr = 0, ring_rd = 0;

void sdi_printf_set_enable(uint8_t enable)
{
    if (enable && !fwd_enabled) {
        ring_wr = 0;
        ring_rd = 0;
        (void)dmi_write_retry(DMI_DATA0, 0, 0);      /* 清残留, 官方 ee00 行为 */
        Delay_Ms(1);
        fwd_enabled = 1;
    } else if (!enable && fwd_enabled) {
        fwd_enabled = 0;
        ring_wr = 0;
        ring_rd = 0;
        /* 若之前因背压暂未取走 DATA0, 禁用时清零握手防止目标端永久阻塞在 printf */
        (void)dmi_write_retry(DMI_DATA0, 0, 0);
    }
}

uint8_t sdi_is_enabled(void) { return fwd_enabled; }

int sdi_ring_get(uint8_t *byte)
{
    if (ring_wr == ring_rd) return -1;
    *byte = cdc_ring[ring_rd];
    ring_rd = (uint16_t)((ring_rd + 1u) % CDC_RING_SIZE);
    return 0;
}

uint16_t sdi_ring_count(void)
{
    return (uint16_t)((ring_wr - ring_rd) % CDC_RING_SIZE);
}

static uint16_t sdi_ring_free(void)
{
    return (uint16_t)((CDC_RING_SIZE - 1u) - sdi_ring_count());
}

void sdi_printf_poll(void)
{
    uint32_t d0 = 0, d1 = 0;
    uint8_t len, payload[7];
    int i;

    if (!fwd_enabled) return;

    /* 背压: 环形缓冲不足 7B 时暂不取走 DATA0, 让目标端自然等待 DATA0==0 握手,
     * 既不丢包也不阻塞主循环处理 EP1/EP2 调试命令 */
    if (sdi_ring_free() < 7u) return;

    if (dmi_read_retry(DMI_DATA0, &d0, 0) != 0) return;

    len = (uint8_t)(d0 & 0xFFuL);
    if (len == 0u) return;

    if (len > 7u) {
        /* 协议错误自锁: 清 data0 重读一次, 仍坏 → 关转发 (官方 gp-0x794 第3清零点) */
        (void)dmi_write_retry(DMI_DATA0, 0, 0);
        Delay_Ms(1);
        if (dmi_read_retry(DMI_DATA0, &d0, 0) != 0 || (d0 & 0xFFuL) > 7uL) {
            fwd_enabled = 0;
        }
        return;
    }

    if (dmi_read_retry(DMI_DATA1, &d1, 0) != 0) return;

    payload[0] = (uint8_t)(d0 >> 8);                 /* data0[31:8] = bytes[0..2] */
    payload[1] = (uint8_t)(d0 >> 16);
    payload[2] = (uint8_t)(d0 >> 24);
    payload[3] = (uint8_t)d1;                        /* data1 = bytes[3..6] */
    payload[4] = (uint8_t)(d1 >> 8);
    payload[5] = (uint8_t)(d1 >> 16);
    payload[6] = (uint8_t)(d1 >> 24);

    for (i = 0; i < (int)len; i++) {
        uint16_t next = (uint16_t)((ring_wr + 1u) % CDC_RING_SIZE);
        if (next == ring_rd) break;
        cdc_ring[ring_wr] = payload[i];
        ring_wr = next;
    }

    (void)dmi_write_retry(DMI_DATA0, 0, 0);          /* 握手: 数据已取 */
}
