/**
 * @file    flash_prog.c
 * @brief   Phase 2 目标 Flash 烧录流水线 — minichlink ramcode + DMI 控制
 *
 * ramcode blob 原样搬运自 refs/oss_refs/ch32v003fun/minichlink/pgm-wch-linke.c:
 *   - bootloader_v1 (512B): CH32V10x
 *   - bootloader_v2 (512B): CH32V20x / CH32V30x
 * 不手写任何臆造指令编码; 所有等待均带 TIM2 硬件超时 (AGENTS.md #1)。
 */

#include "flash_prog.h"
#include <string.h>
#include "usb_transport.h"
#include "wire_phy.h"
#include "dmi_frame.h"
#include "cmd_parser.h"

/* ---- 目标芯片 CH32V30x/V20x Flash 控制器寄存器 (参考 ARCHITECTURE §7) ---- */
#define TGT_FLASH_BASE          0x40022000uL
#define TGT_FLASH_KEYR          (TGT_FLASH_BASE + 0x04uL)
#define TGT_FLASH_OBKEYR        (TGT_FLASH_BASE + 0x08uL)
#define TGT_FLASH_STATR         (TGT_FLASH_BASE + 0x0CuL)
#define TGT_FLASH_CTLR          (TGT_FLASH_BASE + 0x10uL)
#define TGT_FLASH_ADDR          (TGT_FLASH_BASE + 0x14uL)
#define TGT_FLASH_OBR           (TGT_FLASH_BASE + 0x1CuL)
#define TGT_FLASH_WPR           (TGT_FLASH_BASE + 0x20uL)
#define TGT_FLASH_MODEKEYR      (TGT_FLASH_BASE + 0x24uL)

#define TGT_FLASH_KEY1          0x45670123uL
#define TGT_FLASH_KEY2          0xCDEF89ABuL

#define TGT_STATR_BSY           (1uL << 0)
#define TGT_STATR_EOP           (1uL << 5)

#define TGT_CTLR_PG             (1uL << 0)
#define TGT_CTLR_PER            (1uL << 1)
#define TGT_CTLR_MER            (1uL << 2)
#define TGT_CTLR_OBPG           (1uL << 4)
#define TGT_CTLR_OBER           (1uL << 5)
#define TGT_CTLR_STRT           (1uL << 6)
#define TGT_CTLR_LOCK           (1uL << 7)

#define TGT_OB_RDPR_ADDR        0x1FFFF800uL

/* ---- ramcode 操作掩码 (a0): 1=解锁 2=整片擦 4=页擦 8=编程 16=校验 ---- */
#define RAMCODE_OP_UNLOCK       0x01uL
#define RAMCODE_OP_MASS_ERASE   0x02uL
#define RAMCODE_OP_PAGE_ERASE   0x04uL
#define RAMCODE_OP_PROGRAM      0x08uL
#define RAMCODE_OP_VERIFY       0x10uL

/* ================================================================
 * Vendored minichlink WCH ramcode blobs (verbatim from pgm-wch-linke.c)
 * ================================================================ */

/* Flash Bootloader for CH32V10x (512B) */
static const uint8_t s_bootloader_v1[512] = {
    0x93,0x77,0x15,0x00,0x41,0x11,0x99,0xCF,0xB7,0x06,0x67,0x45,0xB7,0x27,0x02,0x40,
    0x93,0x86,0x36,0x12,0x37,0x97,0xEF,0xCD,0xD4,0xC3,0x13,0x07,0xB7,0x9A,0xD8,0xC3,
    0xD4,0xD3,0xD8,0xD3,0x93,0x77,0x25,0x00,0x9D,0xC7,0xB7,0x27,0x02,0x40,0x98,0x4B,
    0xAD,0x66,0x37,0x38,0x00,0x40,0x13,0x67,0x47,0x00,0x98,0xCB,0x98,0x4B,0x93,0x86,
    0xA6,0xAA,0x13,0x67,0x07,0x04,0x98,0xCB,0xD8,0x47,0x05,0x8B,0x63,0x1F,0x07,0x10,
    0x98,0x4B,0x6D,0x9B,0x98,0xCB,0x93,0x77,0x45,0x00,0xA9,0xCB,0x93,0x07,0xF6,0x07,
    0x9D,0x83,0x2E,0xC0,0x2D,0x68,0x81,0x76,0x3E,0xC4,0xB7,0x08,0x02,0x00,0xB7,0x27,
    0x02,0x40,0x37,0x33,0x00,0x40,0x13,0x08,0xA8,0xAA,0xFD,0x16,0x98,0x4B,0x33,0x67,
    0x17,0x01,0x98,0xCB,0x02,0x47,0xD8,0xCB,0x98,0x4B,0x13,0x67,0x07,0x04,0x98,0xCB,
    0xD8,0x47,0x05,0x8B,0x71,0xEF,0x98,0x4B,0x75,0x8F,0x98,0xCB,0x02,0x47,0x13,0x07,
    0x07,0x08,0x3A,0xC0,0x22,0x47,0x7D,0x17,0x3A,0xC4,0x69,0xFB,0x93,0x77,0x85,0x00,
    0xED,0xC3,0x93,0x07,0xF6,0x07,0x2E,0xC0,0x9D,0x83,0x37,0x27,0x02,0x40,0x3E,0xC4,
    0x1C,0x4B,0xC1,0x66,0x37,0x08,0x08,0x00,0xD5,0x8F,0x1C,0xCB,0xA1,0x48,0x37,0x17,
    0x00,0x20,0xB7,0x27,0x02,0x40,0x37,0x03,0x04,0x00,0x94,0x4B,0xB3,0xE6,0x06,0x01,
    0x94,0xCB,0xD4,0x47,0x85,0x8A,0xF5,0xFE,0x82,0x46,0x3A,0x8E,0x36,0xC2,0x46,0xC6,
    0x92,0x46,0x83,0x2E,0x07,0x00,0x41,0x07,0x23,0xA0,0xD6,0x01,0x92,0x46,0x83,0x2E,
    0x47,0xFF,0x23,0xA2,0xD6,0x01,0x92,0x46,0x83,0x2E,0x87,0xFF,0x23,0xA4,0xD6,0x01,
    0x92,0x46,0x03,0x2E,0xCE,0x00,0x23,0xA6,0xC6,0x01,0x94,0x4B,0xB3,0xE6,0x66,0x00,
    0x94,0xCB,0xD4,0x47,0x85,0x8A,0xF5,0xFE,0x92,0x46,0x3A,0x8E,0xC1,0x06,0x36,0xC2,
    0xB2,0x46,0xFD,0x16,0x36,0xC6,0xCD,0xFE,0x82,0x46,0xD4,0xCB,0x94,0x4B,0x93,0xE6,
    0x06,0x04,0x94,0xCB,0xD4,0x47,0x85,0x8A,0xF5,0xFE,0xD4,0x47,0xD1,0x8A,0x85,0xC6,
    0xD8,0x47,0xB7,0x06,0xF3,0xFF,0xFD,0x16,0x13,0x67,0x47,0x01,0xD8,0xC7,0x98,0x4B,
    0x21,0x45,0x75,0x8F,0x98,0xCB,0x41,0x01,0x02,0x90,0x23,0x20,0xD8,0x00,0xE9,0xBD,
    0x23,0x20,0x03,0x01,0x31,0xBF,0x82,0x46,0x93,0x86,0x06,0x08,0x36,0xC0,0xA2,0x46,
    0xFD,0x16,0x36,0xC4,0xB9,0xFA,0x98,0x4B,0xB7,0x06,0xF3,0xFF,0xFD,0x16,0x75,0x8F,
    0x98,0xCB,0x41,0x89,0x15,0xC9,0x2E,0xC0,0x0D,0x06,0x02,0xC4,0x09,0x82,0x32,0xC6,
    0xB7,0x17,0x00,0x20,0x98,0x43,0x13,0x86,0x47,0x00,0xA2,0x47,0x82,0x46,0x8A,0x07,
    0xB6,0x97,0x9C,0x43,0x63,0x1C,0xF7,0x00,0xA2,0x47,0x85,0x07,0x3E,0xC4,0xA2,0x46,
    0x32,0x47,0xB2,0x87,0xE3,0xE0,0xE6,0xFE,0x01,0x45,0x71,0xBF,0x41,0x45,0x61,0xBF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF
};

/* Flash Bootloader for CH32V20x / CH32V30x (512B) */
static const uint8_t s_bootloader_v2[512] = {
    0x93,0x77,0x15,0x00,0x41,0x11,0x99,0xCF,0xB7,0x06,0x67,0x45,0xB7,0x27,0x02,0x40,
    0x93,0x86,0x36,0x12,0x37,0x97,0xEF,0xCD,0xD4,0xC3,0x13,0x07,0xB7,0x9A,0xD8,0xC3,
    0xD4,0xD3,0xD8,0xD3,0x93,0x77,0x25,0x00,0x95,0xC7,0xB7,0x27,0x02,0x40,0x98,0x4B,
    0xAD,0x66,0x37,0x38,0x00,0x40,0x13,0x67,0x47,0x00,0x98,0xCB,0x98,0x4B,0x93,0x86,
    0xA6,0xAA,0x13,0x67,0x07,0x04,0x98,0xCB,0xD8,0x47,0x05,0x8B,0x61,0xEB,0x98,0x4B,
    0x6D,0x9B,0x98,0xCB,0x93,0x77,0x45,0x00,0xA9,0xCB,0x93,0x07,0xF6,0x0F,0xA1,0x83,
    0x2E,0xC0,0x2D,0x68,0x81,0x76,0x3E,0xC4,0xB7,0x08,0x02,0x00,0xB7,0x27,0x02,0x40,
    0x37,0x33,0x00,0x40,0x13,0x08,0xA8,0xAA,0xFD,0x16,0x98,0x4B,0x33,0x67,0x17,0x01,
    0x98,0xCB,0x02,0x47,0xD8,0xCB,0x98,0x4B,0x13,0x67,0x07,0x04,0x98,0xCB,0xD8,0x47,
    0x05,0x8B,0x41,0xEB,0x98,0x4B,0x75,0x8F,0x98,0xCB,0x02,0x47,0x13,0x07,0x07,0x10,
    0x3A,0xC0,0x22,0x47,0x7D,0x17,0x3A,0xC4,0x69,0xFB,0x93,0x77,0x85,0x00,0xD5,0xCB,
    0x93,0x07,0xF6,0x0F,0x2E,0xC0,0xA1,0x83,0x3E,0xC4,0x37,0x27,0x02,0x40,0x1C,0x4B,
    0xC1,0x66,0x41,0x68,0xD5,0x8F,0x1C,0xCB,0xB7,0x16,0x00,0x20,0xB7,0x27,0x02,0x40,
    0x93,0x08,0x00,0x04,0x37,0x03,0x20,0x00,0x98,0x4B,0x33,0x67,0x07,0x01,0x98,0xCB,
    0xD8,0x47,0x05,0x8B,0x75,0xFF,0x02,0x47,0x3A,0xC2,0x46,0xC6,0x32,0x47,0x0D,0xEF,
    0x98,0x4B,0x33,0x67,0x67,0x00,0x98,0xCB,0xD8,0x47,0x05,0x8B,0x75,0xFF,0xD8,0x47,
    0x41,0x8B,0x39,0xC3,0xD8,0x47,0xC1,0x76,0xFD,0x16,0x13,0x67,0x07,0x01,0xD8,0xC7,
    0x98,0x4B,0x21,0x45,0x75,0x8F,0x98,0xCB,0x41,0x01,0x02,0x90,0x23,0x20,0xD8,0x00,
    0x25,0xB7,0x23,0x20,0x03,0x01,0xA5,0xB7,0x12,0x47,0x13,0x8E,0x46,0x00,0x94,0x42,
    0x14,0xC3,0x12,0x47,0x11,0x07,0x3A,0xC2,0x32,0x47,0x7D,0x17,0x3A,0xC6,0xD8,0x47,
    0x09,0x8B,0x75,0xFF,0xF2,0x86,0x5D,0xB7,0x02,0x47,0x13,0x07,0x07,0x10,0x3A,0xC0,
    0x22,0x47,0x7D,0x17,0x3A,0xC4,0x49,0xF3,0x98,0x4B,0xC1,0x76,0xFD,0x16,0x75,0x8F,
    0x98,0xCB,0x41,0x89,0x15,0xC9,0x2E,0xC0,0x0D,0x06,0x02,0xC4,0x09,0x82,0x32,0xC6,
    0xB7,0x17,0x00,0x20,0x98,0x43,0x13,0x86,0x47,0x00,0xA2,0x47,0x82,0x46,0x8A,0x07,
    0xB6,0x97,0x9C,0x43,0x63,0x1C,0xF7,0x00,0xA2,0x47,0x85,0x07,0x3E,0xC4,0xA2,0x46,
    0x32,0x47,0xB2,0x87,0xE3,0xE0,0xE6,0xFE,0x01,0x45,0xBD,0xBF,0x41,0x45,0xAD,0xBF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF
};

/* ================================================================
 * 流水线状态与本地缓冲 (静态分配, 不在 ISR 改写指针)
 * ================================================================ */

typedef struct {
    flash_pipe_state_t state;
    uint32_t region_base;
    uint32_t region_len;
    uint32_t region_pos;
    uint32_t swd_pos;
    uint32_t ramcode_addr;
    uint32_t page_buf_addr;
    uint16_t ramcode_rx_len;
    uint16_t page_fill;
    uint16_t read_buf_len;
    uint16_t read_buf_pos;
    uint16_t pp_len[2];
    uint8_t  stream_active;
    uint8_t  pp_tx_idx;
    uint8_t  pp_prefetched;
    uint8_t  ramcode_loaded;
    uint8_t  verify_en;
    uint8_t  short_region;
    uint8_t  mass_erased;
    uint8_t  read_bswap32;
    uint8_t  last_err;
} flash_pipe_t;

static void bswap32_buf(uint8_t *buf, uint32_t len)
{
    uint32_t i;
    for (i = 0uL; i + 3uL < len; i += 4uL) {
        uint8_t t0 = buf[i];
        uint8_t t1 = buf[i + 1uL];
        buf[i]       = buf[i + 3uL];
        buf[i + 1uL] = buf[i + 2uL];
        buf[i + 2uL] = t1;
        buf[i + 3uL] = t0;
    }
}

static flash_pipe_t s_pipe;
static uint8_t s_ramcode_buf[TARGET_RAMCODE_MAX_LEN];
static uint8_t s_page_buf[TARGET_FLASH_BATCH_SIZE];

/* ---- 内部辅助: 目标 SRAM 块写 / Flash BSY 轮询 (TIM2 超时) ---- */

static uint32_t resolve_ramcode_addr(void)
{
    return (g_sess.buf_ram0 != 0uL) ? g_sess.buf_ram0 : TARGET_SRAM_CODE_DEFAULT;
}

static uint32_t resolve_page_buf_addr(void)
{
    return (g_sess.buf_ram1 != 0uL) ? g_sess.buf_ram1 : TARGET_SRAM_BUF_DEFAULT;
}

static int tgt_flash_wait_bsy(uint32_t timeout_ms)
{
    tim_timeout_t tout;
    uint32_t st = 0;

    tim_timeout_start_ms(&tout, timeout_ms);
    while (1) {
        if (dmi_target_mem_read32(TGT_FLASH_STATR, &st) != 0) return -1;
        if ((st & TGT_STATR_BSY) == 0uL) {
            if ((st & 0x00000014uL) != 0uL) {        /* PGERR (bit2) | WRPRTERR (bit4) */
                (void)dmi_target_mem_write32(TGT_FLASH_STATR, 0x00000034uL);
                return -1;
            }
            return 0;
        }
        if (tim_timeout_expired(&tout)) return -1;
    }
}

static int tgt_flash_unlock(void)
{
    if (dmi_target_mem_write32(TGT_FLASH_KEYR, TGT_FLASH_KEY1) != 0) return -1;
    if (dmi_target_mem_write32(TGT_FLASH_KEYR, TGT_FLASH_KEY2) != 0) return -1;
    return 0;
}

static int tgt_sram_write_block(uint32_t dst_addr, const uint8_t *src, uint32_t len)
{
    return dmi_target_mem_write_block(dst_addr, src, len);
}

/* 在目标芯片执行已加载的 ramcode:
 *   a0(x10)=op_mask, a1(x11)=flash_addr, a2(x12)=len, a3(x13)=sram_buf_addr,
 *   dpc=ramcode_addr → resume(等 allresumeack 并清 resumereq) → TIM2 轮询 allhalted */
static int flash_prog_exec_ramcode(uint32_t op_mask, uint32_t flash_addr,
                                   uint32_t sram_buf, uint32_t len, uint32_t timeout_ms)
{
    tim_timeout_t tout;
    uint32_t st = 0;
    uint32_t rc = 0;

    if (dmi_halt_target() != 0) { s_pipe.last_err = 0xD1u; return -1; }
    /* 确保 DCSR.ebreakm=1 (bit15) 且关掉目标全局中断 (mstatus.MIE=0)，
     * 防止目标在运行原固件中断时被抢占跳进 MTVEC 导致 ramcode 超时 (0xE1) */
    if (dmi_write_csr(DMI_CSR_DCSR, 0x40008003uL) != 0) { s_pipe.last_err = 0xD2u; return -1; }
    if (dmi_write_csr(0x0300u, 0x00001800uL) != 0) { s_pipe.last_err = 0xD2u; return -1; }
    if (dmi_write_gpr(2u, 0x20004000uL) != 0) { s_pipe.last_err = 0xD3u; return -1; }
    if (dmi_write_gpr(10u, op_mask) != 0) { s_pipe.last_err = 0xD4u; return -1; }
    if (dmi_write_gpr(11u, flash_addr) != 0) { s_pipe.last_err = 0xD5u; return -1; }
    if (dmi_write_gpr(12u, len) != 0) { s_pipe.last_err = 0xD6u; return -1; }
    if (dmi_write_gpr(13u, sram_buf) != 0) { s_pipe.last_err = 0xD7u; return -1; }
    if (dmi_write_csr(DMI_CSR_DPC, s_pipe.ramcode_addr) != 0) { s_pipe.last_err = 0xD8u; return -1; }
    if (dmi_resume_target() != 0) { s_pipe.last_err = 0xD9u; return -1; }
    Delay_Us(200);

    tim_timeout_start_ms(&tout, timeout_ms);
    while (1) {
        if (dmi_read_retry(DMI_DMSTATUS, &st, 0) == 0) {
            if (st != 0xFFFFFFFFuL && (st & 0x0FuL) == 0x02uL && (st & (1uL << 9)) != 0uL) {
                break;                                   /* 确认有效 DMSTATUS 且 allhalted */
            }
        }
        if (tim_timeout_expired(&tout)) {
            (void)dmi_halt_target();
            s_pipe.last_err = 0xE1u;
            return -1;
        }
    }

    (void)dmi_write_retry(DMI_ABSTRACTCS, 0x00000700uL, 0);
    if (dmi_read_gpr(10u, &rc) != 0) { s_pipe.last_err = 0xDAu; return -1; }
    if (rc != 0uL) {
        s_pipe.last_err = (uint8_t)(rc & 0xFFuL);
        return -1;
    }
    return 0;
}

/* 提交当前 s_page_buf (1..16 页, 最多 4KB) 到目标 Flash */
static int flash_prog_commit_page(uint32_t flash_addr, uint16_t valid_len)
{
    uint32_t op_mask;
    uint16_t padded_len = (uint16_t)((valid_len + (TARGET_FLASH_PAGE_SIZE - 1u))
                                     & ~(TARGET_FLASH_PAGE_SIZE - 1u));
    uint8_t use_per_4k;

    if (padded_len == 0u) padded_len = TARGET_FLASH_PAGE_SIZE;
    if (padded_len > TARGET_FLASH_BATCH_SIZE) padded_len = TARGET_FLASH_BATCH_SIZE;

    if (valid_len < padded_len) {
        memset(&s_page_buf[valid_len], 0xFF, (size_t)(padded_len - valid_len));
    }

    /* CH32V20x/V30x (family 5/6) 4KB 对齐整块未整片擦时:
     *   用 1 次标准 4KB 页擦 (PER, ~16ms) 替代 16 次 256B 快速页擦 (FTPER, ~256ms),
     *   并与 4KB SWD 写目标 SRAM (~14ms) 硬件并行重叠 (PROGBUF 仅访问 DM+SRAM, 不碰 Flash)! */
    use_per_4k = (!s_pipe.mass_erased &&
                  (g_sess.chip_family == 5u || g_sess.chip_family == 6u) &&
                  (flash_addr & 0xFFFuL) == 0uL &&
                  padded_len == 4096u) ? 1u : 0u;

    if (use_per_4k) {
        uint32_t ctlr = 0;
        int sram_rc;

        if (dmi_halt_target() != 0) { s_pipe.last_err = 0xE3u; return -1; }
        if (tgt_flash_unlock() != 0) { s_pipe.last_err = 0xE4u; return -1; }
        if (tgt_flash_wait_bsy(200uL) != 0) { s_pipe.last_err = 0xE5u; return -1; }
        if (dmi_target_mem_read32(TGT_FLASH_CTLR, &ctlr) != 0) { s_pipe.last_err = 0xE6u; return -1; }
        ctlr = (ctlr & ~(TGT_CTLR_PG | TGT_CTLR_MER | TGT_CTLR_OBPG | TGT_CTLR_OBER)) | TGT_CTLR_PER;
        if (dmi_target_mem_write32(TGT_FLASH_CTLR, ctlr) != 0) { s_pipe.last_err = 0xE6u; return -1; }
        if (dmi_target_mem_write32(TGT_FLASH_ADDR, flash_addr) != 0) { s_pipe.last_err = 0xE6u; return -1; }
        if (dmi_target_mem_write32(TGT_FLASH_CTLR, ctlr | TGT_CTLR_STRT) != 0) { s_pipe.last_err = 0xE6u; return -1; }

        /* 在 Flash 控制器硬件擦除本 4KB 的同时, 经 SWD 把 4KB 数据流式写入目标 SRAM */
        sram_rc = tgt_sram_write_block(s_pipe.page_buf_addr, s_page_buf, (uint32_t)padded_len);

        if (tgt_flash_wait_bsy(500uL) != 0) {
            (void)dmi_target_mem_write32(TGT_FLASH_CTLR, ctlr & ~(TGT_CTLR_PER | TGT_CTLR_STRT));
            s_pipe.last_err = 0xE7u;
            return -1;
        }
        (void)dmi_target_mem_write32(TGT_FLASH_CTLR, ctlr & ~(TGT_CTLR_PER | TGT_CTLR_STRT));
        (void)dmi_target_mem_write32(TGT_FLASH_STATR, 0x00000034uL);
        if (sram_rc != 0) {
            s_pipe.last_err = 0xE2u;
            return -1;
        }
    } else {
        if (tgt_sram_write_block(s_pipe.page_buf_addr, s_page_buf, (uint32_t)padded_len) != 0) {
            s_pipe.last_err = 0xE2u;
            return -1;
        }
    }

    op_mask = RAMCODE_OP_UNLOCK | RAMCODE_OP_PROGRAM;
    if (!s_pipe.mass_erased && !use_per_4k) {
        op_mask |= RAMCODE_OP_PAGE_ERASE;                /* 尾块/非4KB对齐/非V20x/V30x 走 256B 快速页擦 */
    }
    if (s_pipe.verify_en) {
        op_mask |= RAMCODE_OP_VERIFY;
    }

    if (flash_prog_exec_ramcode(op_mask, flash_addr, s_pipe.page_buf_addr,
                                (uint32_t)padded_len, 2000uL) != 0) {
        return -1;
    }
    return 0;
}

/* ================================================================
 * 对外接口
 * ================================================================ */

void flash_prog_reset(void)
{
    if (s_pipe.stream_active) {
        dmi_read_stream_abort();
    }
    memset(&s_pipe, 0, sizeof(s_pipe));
    s_pipe.state = FLASH_PIPE_IDLE;
    s_pipe.ramcode_addr = TARGET_SRAM_CODE_DEFAULT;
    s_pipe.page_buf_addr = TARGET_SRAM_BUF_DEFAULT;
}

uint8_t flash_prog_ep2_rx_active(void)
{
    return (s_pipe.state == FLASH_PIPE_RX_RAMCODE ||
            s_pipe.state == FLASH_PIPE_RX_DATA) ? 1u : 0u;
}

uint8_t flash_prog_ep2_accepts_packet(const uint8_t *buf, uint16_t len)
{
    if (s_pipe.state == FLASH_PIPE_RX_DATA) {
        return 1u;
    }
    if (s_pipe.state == FLASH_PIPE_RX_RAMCODE) {
        /* 复合 WinUSB 配置下控制命令与数据流共享 EP2 OUT：
         * 放行 4 字节 0x81 0x02 0x01 0x07..0x0B (提交/复位) 与 0x81 0x0D 0x01 0x01 (探测) */
        if (len == 4u && buf[0] == 0x81u && buf[2] == 0x01u &&
            ((buf[1] == 0x02u && buf[3] >= 0x07u && buf[3] <= 0x0Bu) ||
             (buf[1] == 0x0Du && buf[3] == 0x01u))) {
            return 0u;
        }
        return 1u;
    }
    return 0u;
}

uint8_t flash_prog_last_error(void)
{
    return s_pipe.last_err;
}

uint8_t flash_prog_is_busy(void)
{
    return (s_pipe.state != FLASH_PIPE_IDLE) ? 1u : 0u;
}

/* 若当前存在未关闭的流式读(ABSTRACTAUTO=1), 在切入新事务前安全中止 */
static void flash_prog_abort_active_stream(void)
{
    if (s_pipe.stream_active) {
        dmi_read_stream_abort();
        s_pipe.stream_active = 0u;
    }
    s_pipe.pp_prefetched = 0u;
}

/* 组 0x01 / 0x0A: 按官方族表对齐规则设定写入区域 */
int flash_prog_set_region(uint32_t base, uint32_t len, uint8_t family, uint8_t is_short)
{
    uint32_t align = 256uL;

    flash_prog_abort_active_stream();
    s_pipe.state = FLASH_PIPE_IDLE;
    if (!is_short) {
        uint8_t f = (uint8_t)(family & 0x1Fu);
        if (f == 3u || f == 7u) {
            s_pipe.last_err = 0x01u;
            return -1;
        } else if (f == 0u) {
            align = 128uL;
        } else if (f == 8u) {
            align = 64uL;
        } else {
            align = 256uL;
        }
        if (len > 0uL && (len % align) != 0uL) {
            if (len > (0xFFFFFFFFuL - (align - 1uL))) {
                s_pipe.last_err = 0x02u;
                return -1;
            }
            len = (len + align - 1uL) & ~(align - 1uL);
        }
    }
    if (base > (0xFFFFFFFFuL - len)) {
        s_pipe.last_err = 0x02u;
        return -1;
    }

    s_pipe.region_base  = base;
    s_pipe.region_len   = len;
    s_pipe.region_pos   = 0uL;
    s_pipe.page_fill    = 0u;
    s_pipe.short_region = is_short;
    s_pipe.last_err     = 0u;
    g_sess.region_base  = base;
    g_sess.region_len   = len;
    return 0;
}

/* 组 0x03: 设置读取区域 */
int flash_prog_set_read_region(uint32_t base, uint32_t len)
{
    flash_prog_abort_active_stream();
    s_pipe.state = FLASH_PIPE_IDLE;
    if (base > (0xFFFFFFFFuL - len)) {
        s_pipe.last_err = 0x03u;
        return -1;
    }
    s_pipe.region_base = base;
    s_pipe.region_len  = len;
    s_pipe.region_pos  = 0uL;
    s_pipe.last_err    = 0u;
    g_sess.region_base = base;
    g_sess.region_len  = len;
    return 0;
}

/* 0x02-01: Mass Erase (通过目标 Flash 控制器 MER + STRT, TIM2 硬件超时) */
int flash_prog_mass_erase(void)
{
    uint32_t ctlr = 0;

    flash_prog_abort_active_stream();
    s_pipe.state = FLASH_PIPE_IDLE;
    if (dmi_halt_target() != 0) { s_pipe.last_err = 0x10u; return -1; }
    if (tgt_flash_unlock() != 0) { s_pipe.last_err = 0x11u; return -1; }
    if (tgt_flash_wait_bsy(200uL) != 0) { s_pipe.last_err = 0x12u; return -1; }

    if (dmi_target_mem_read32(TGT_FLASH_CTLR, &ctlr) != 0) { s_pipe.last_err = 0x13u; return -1; }
    ctlr |= TGT_CTLR_MER;
    if (dmi_target_mem_write32(TGT_FLASH_CTLR, ctlr) != 0) { s_pipe.last_err = 0x14u; return -1; }
    ctlr |= TGT_CTLR_STRT;
    if (dmi_target_mem_write32(TGT_FLASH_CTLR, ctlr) != 0) { s_pipe.last_err = 0x15u; return -1; }

    if (tgt_flash_wait_bsy(2000uL) != 0) { s_pipe.last_err = 0x16u; return -1; }

    ctlr &= ~(TGT_CTLR_MER | TGT_CTLR_STRT);
    if (dmi_target_mem_write32(TGT_FLASH_CTLR, ctlr) != 0) { s_pipe.last_err = 0x17u; return -1; }
    /* 清 STATR(EOP/PGERR/WRPRTERR) 保证后续快速编程前 Flash 状态干净 */
    (void)dmi_target_mem_write32(TGT_FLASH_STATR, 0x00000034uL);
    /* CH32V30x 官方库 FLASH_EraseAllPages 在 MER 结束清 BSY 后额外延时等待阵列恢复 (~80ms 安全裕量) */
    Delay_Ms(80);
    s_pipe.mass_erased = 1u;
    s_pipe.last_err = 0u;
    return 0;
}

/* 0x02-05: 准备经 EP2 OUT 接收主机发来的 ramcode blob */
int flash_prog_begin_ramcode_rx(void)
{
    flash_prog_abort_active_stream();
    s_pipe.ramcode_rx_len = 0u;
    s_pipe.ramcode_loaded = 0u;
    s_pipe.ramcode_addr   = resolve_ramcode_addr();
    s_pipe.page_buf_addr  = resolve_page_buf_addr();
    s_pipe.state          = FLASH_PIPE_RX_RAMCODE;
    s_pipe.last_err       = 0u;
    return 0;
}

/* 0x02-07: 把已接收的 ramcode (若主机未发送则用内置 minichlink blob) 写入目标 SRAM */
int flash_prog_commit_ramcode(uint8_t family)
{
    const uint8_t *blob;
    uint32_t blob_len;

    s_pipe.ramcode_addr  = resolve_ramcode_addr();
    s_pipe.page_buf_addr = resolve_page_buf_addr();

    /* 始终加载与本固件 exec_ramcode 调用约定 (a0..a3) 匹配的内置 ramcode，
     * 避免 wlink / WCH-LinkUtility 上传的官方专有 Flash OP blob 与本固件 ABI 不一致 */
    if (family == 1u) {
        blob     = s_bootloader_v1;
        blob_len = sizeof(s_bootloader_v1);
    } else {
        blob     = s_bootloader_v2;
        blob_len = sizeof(s_bootloader_v2);
    }

    if (dmi_halt_target() != 0) {
        s_pipe.last_err = 0x20u;
        s_pipe.state = FLASH_PIPE_IDLE;
        return -1;
    }
    if (tgt_sram_write_block(s_pipe.ramcode_addr, blob, blob_len) != 0) {
        s_pipe.last_err = 0x21u;
        s_pipe.state = FLASH_PIPE_IDLE;
        return -1;
    }

    s_pipe.ramcode_loaded = 1u;
    s_pipe.state          = FLASH_PIPE_IDLE;
    s_pipe.last_err       = 0u;
    return 0;
}

/* 0x02-02/03/04: 开启 EP2 OUT 烧录数据流 */
int flash_prog_begin_write(uint8_t family, uint8_t verify)
{
    flash_prog_abort_active_stream();
    if (s_pipe.region_len == 0uL) {
        s_pipe.state    = FLASH_PIPE_IDLE;
        s_pipe.last_err = 0u;
        return 0;
    }
    if (!s_pipe.ramcode_loaded) {
        if (flash_prog_commit_ramcode(family) != 0) return -1;
    }
    s_pipe.region_pos = 0uL;
    s_pipe.page_fill  = 0u;
    s_pipe.verify_en  = verify ? 1u : 0u;
    s_pipe.state      = FLASH_PIPE_RX_DATA;
    s_pipe.last_err   = 0u;
    return 0;
}

/* 单次 ABSTRACTAUTO 流式读填充一个 512B 乒乓缓冲 */
static int flash_prog_stream_fill_next(uint8_t buf_idx)
{
    uint8_t *dst = &s_page_buf[(uint32_t)buf_idx * 512uL];

    if (s_pipe.swd_pos + 512uL >= s_pipe.region_len) {
        if (wire_read_data01_burst(dst, 63uL) != 0) {
            dmi_read_stream_abort();
            s_pipe.stream_active = 0u;
            return -1;
        }
        if (dmi_read_stream_end(dst + 504uL) != 0) {
            dmi_read_stream_abort();
            s_pipe.stream_active = 0u;
            return -1;
        }
        s_pipe.stream_active = 0u;
    } else {
        if (wire_read_data01_burst(dst, 64uL) != 0) {
            dmi_read_stream_abort();
            s_pipe.stream_active = 0u;
            return -1;
        }
    }
    if (s_pipe.read_bswap32) {
        bswap32_buf(dst, 512uL);
    }
    s_pipe.swd_pos += 512uL;
    s_pipe.pp_len[buf_idx] = 512u;
    return 0;
}

/* 0x02-06(LE)/0x02-0C(BE): 开启读内存泵 (在 flash_prog_poll 中经 EP2 IN 流出) */
int flash_prog_begin_read_pump(uint8_t bswap32)
{
    flash_prog_abort_active_stream();
    s_pipe.state = FLASH_PIPE_IDLE;
    if (s_pipe.region_len == 0uL) {
        return 0;
    }
    if (dmi_halt_target() != 0) {
        s_pipe.last_err = 0x31u;
        return -1;
    }
    s_pipe.region_pos    = 0uL;
    s_pipe.swd_pos       = 0uL;
    s_pipe.read_buf_len  = 0u;
    s_pipe.read_buf_pos  = 0u;
    s_pipe.stream_active = 0u;
    s_pipe.pp_tx_idx     = 0u;
    s_pipe.pp_prefetched = 0u;
    s_pipe.read_bswap32  = bswap32;
    s_pipe.state         = FLASH_PIPE_TX_READ;
    s_pipe.last_err      = 0u;

    /* Gear 0 + USBHS(512B) + 512B 对齐大块读: 启用单次 ABSTRACTAUTO + 512B 乒乓流水线 */
    if (wire_get_speed() == WIRE_SPD_GEAR0 &&
        g_wire_sample_phase == 0u &&
        g_dmi_mem_mode == DMI_MEM_MODE_PROGBUF &&
        usb_transport_bulk_mps() == 512u &&
        (s_pipe.region_base & 3uL) == 0uL &&
        (s_pipe.region_len & 511uL) == 0uL &&
        s_pipe.region_len >= 512uL) {
        if (dmi_read_stream_begin(s_pipe.region_base) == 0) {
            s_pipe.stream_active = 1u;
            if (flash_prog_stream_fill_next(0u) != 0) {
                s_pipe.last_err = 0x32u;
                s_pipe.state = FLASH_PIPE_IDLE;
                return -1;
            }
            s_pipe.pp_tx_idx     = 1u;   /* 待发槽为 buf[0] (pp_tx_idx ^ 1) */
            s_pipe.pp_prefetched = 1u;
        }
    }
    return 0;
}

/* EP2 OUT 数据包回调 (主循环上下文调用, 非 ISR; 兼容 FS 64B 与 HS 512B) */
void flash_prog_on_ep2_out(const uint8_t *buf, uint16_t len)
{
    if (len == 0u) return;
    if (len > 512u) len = 512u;

    if (s_pipe.state == FLASH_PIPE_RX_RAMCODE) {
        uint16_t room = (uint16_t)(TARGET_RAMCODE_MAX_LEN - s_pipe.ramcode_rx_len);
        uint16_t copy = (len < room) ? len : room;
        if (copy > 0u) {
            memcpy(&s_ramcode_buf[s_pipe.ramcode_rx_len], buf, copy);
            s_pipe.ramcode_rx_len = (uint16_t)(s_pipe.ramcode_rx_len + copy);
        }
        if (len > room) {
            s_pipe.last_err = 0x22u;
        }
        return;
    }

    if (s_pipe.state == FLASH_PIPE_RX_DATA) {
        uint16_t off = 0u;
        while (off < len && s_pipe.region_pos < s_pipe.region_len) {
            uint16_t page_room = (uint16_t)(TARGET_FLASH_BATCH_SIZE - s_pipe.page_fill);
            uint16_t pkt_rem   = (uint16_t)(len - off);
            uint32_t reg_rem   = s_pipe.region_len - s_pipe.region_pos;
            uint16_t take      = (pkt_rem < page_room) ? pkt_rem : page_room;

            if ((uint32_t)take > reg_rem) take = (uint16_t)reg_rem;

            memcpy(&s_page_buf[s_pipe.page_fill], &buf[off], take);
            s_pipe.page_fill   = (uint16_t)(s_pipe.page_fill + take);
            s_pipe.region_pos += (uint32_t)take;
            off                = (uint16_t)(off + take);

            if (s_pipe.page_fill == TARGET_FLASH_BATCH_SIZE ||
                s_pipe.region_pos >= s_pipe.region_len) {
                uint32_t page_addr = s_pipe.region_base + s_pipe.region_pos - (uint32_t)s_pipe.page_fill;
                int commit_rc = flash_prog_commit_page(page_addr, s_pipe.page_fill);
                uint8_t blk_ack[4];
                tim_timeout_t tx_to;

                blk_ack[0] = 0x41u;
                blk_ack[1] = 0x01u;
                blk_ack[2] = 0x01u;
                blk_ack[3] = (commit_rc == 0) ? 0x04u : (s_pipe.last_err ? s_pipe.last_err : 0xFFu);
                tim_timeout_start_ms(&tx_to, 50uL);
                while (!usb_transport_ep_tx_ready(2u) && !tim_timeout_expired(&tx_to)) {
                }
                if (!usb_transport_ep_tx_ready(2u)) {
                    s_pipe.last_err = 0xE8u;
                    s_pipe.state    = FLASH_PIPE_IDLE;
                    return;
                }
                usb_transport_ep_send(2u, blk_ack, 4u);
                if (commit_rc != 0) {
                    s_pipe.state = FLASH_PIPE_IDLE;
                    return;
                }
                s_pipe.page_fill = 0u;
            }
        }
        if (s_pipe.region_pos >= s_pipe.region_len) {
            s_pipe.state = FLASH_PIPE_IDLE;
            s_pipe.mass_erased = 0u; /* 本次区域写完后清除整片擦标记，后续局部/IAP 写必须执行页擦 */
        }
    }
}

/* 主循环轮询: 处理读内存 EP2 IN 泵
 *   - Gear 0 + USBHS(512B) 对齐大块读: 512B 乒乓流水线 + 单次 ABSTRACTAUTO (SWD 与 USBHS 硬件 DMA 100% 重叠)
 *   - 其他场景: 4KB 批量预取进 s_page_buf */
void flash_prog_poll(void)
{
    uint32_t rem, batch, mps;
    uint16_t avail, chunk;

    if (s_pipe.state != FLASH_PIPE_TX_READ) return;

    if (s_pipe.stream_active || s_pipe.pp_prefetched) {
        if (!usb_transport_ep_tx_ready(2u)) {
            return; /* 等上包 IN 完成(UEP2_TX_CTRL==NAK)后再关 USB 中断读 SWD，消除重复包竞态 */
        }
        if (s_pipe.pp_prefetched) {
            uint8_t next_idx = (uint8_t)(s_pipe.pp_tx_idx ^ 1u);
            s_pipe.pp_tx_idx     = next_idx;
            s_pipe.pp_prefetched = 0u;
            usb_transport_ep_send(2u, &s_page_buf[(uint32_t)next_idx * 512uL], s_pipe.pp_len[next_idx]);
            s_pipe.region_pos += (uint32_t)s_pipe.pp_len[next_idx];
            if (s_pipe.region_pos >= s_pipe.region_len) {
                s_pipe.state = FLASH_PIPE_IDLE;
            }
            return;
        }
        if (s_pipe.stream_active && s_pipe.swd_pos < s_pipe.region_len) {
            if (flash_prog_stream_fill_next((uint8_t)(s_pipe.pp_tx_idx ^ 1u)) != 0) {
                s_pipe.last_err = 0x33u;
                s_pipe.state = FLASH_PIPE_IDLE;
                return;
            }
            s_pipe.pp_prefetched = 1u;
        }
        return;
    }

    if (!usb_transport_ep_tx_ready(2u)) {
        return;                                          /* 上一包尚未被主机取走 */
    }

    if (s_pipe.region_pos >= s_pipe.region_len) {
        s_pipe.state = FLASH_PIPE_IDLE;
        return;
    }

    if (s_pipe.read_buf_pos >= s_pipe.read_buf_len) {
        rem   = s_pipe.region_len - s_pipe.region_pos;
        batch = (rem > TARGET_FLASH_BATCH_SIZE) ? TARGET_FLASH_BATCH_SIZE : rem;
        if (dmi_target_mem_read_block(s_pipe.region_base + s_pipe.region_pos, s_page_buf, batch) != 0) {
            s_pipe.last_err = 0x30u;
            s_pipe.state = FLASH_PIPE_IDLE;
            return;
        }
        if (s_pipe.read_bswap32) {
            bswap32_buf(s_page_buf, batch);
        }
        s_pipe.read_buf_len = (uint16_t)batch;
        s_pipe.read_buf_pos = 0u;
    }

    mps   = (uint32_t)usb_transport_bulk_mps();
    avail = (uint16_t)(s_pipe.read_buf_len - s_pipe.read_buf_pos);
    chunk = (avail > mps) ? (uint16_t)mps : avail;

    usb_transport_ep_send(2u, &s_page_buf[s_pipe.read_buf_pos], chunk);
    s_pipe.read_buf_pos = (uint16_t)(s_pipe.read_buf_pos + chunk);
    s_pipe.region_pos  += (uint32_t)chunk;

    if (s_pipe.region_pos >= s_pipe.region_len) {
        s_pipe.state = FLASH_PIPE_IDLE;
    }
}

/* ================================================================
 * 组 0x06: 读写保护 (CheckReadPro / DisableReadPro / EnableReadPro / Ex)
 * ================================================================ */

int flash_prog_check_rdp(void)
{
    uint32_t obr = 0;
    if (dmi_target_mem_read32(TGT_FLASH_OBR, &obr) != 0) return -1;
    /* 官方语义: 1=保护 (OBR bit1 RDPRT==1), 2=未保护 */
    return ((obr & (1uL << 1)) != 0uL) ? 1 : 2;
}

static uint16_t ob_pack_byte(uint8_t b)
{
    return (uint16_t)b | ((uint16_t)(uint8_t)(~b) << 8);
}

static uint8_t ob_halfword_valid(uint16_t hw)
{
    return (((uint8_t)(hw & 0xFFu) ^ (uint8_t)(hw >> 8)) == 0xFFu) ? 1u : 0u;
}

/* 统一安全的 Option Bytes 读-改-写:
 *   - 任意 OB word / OBR / WPR 读取失败立即中止，绝不带着损坏备份执行 OBER 擦除
 *   - 校验补码字节，无变化则跳过擦写保护寿命
 *   - 写完重载后回读 FLASH->OBR 确认目标位生效 */
static int tgt_write_option_bytes(uint8_t set_rdpr, uint8_t rdpr_byte,
                                  uint8_t clear_wrp,
                                  uint8_t user_mask, uint8_t user_val)
{
    uint32_t ctlr = 0, obr = 0, wpr = 0;
    uint16_t orig_ob[8], ob[8];
    int i;

    flash_prog_abort_active_stream();
    s_pipe.state = FLASH_PIPE_IDLE;
    if (dmi_halt_target() != 0) return -1;

    /* 备份现有 16 字节选项字节 (RDPR/USER/DATA0/DATA1/WRPR0..3); 读失败立即中止 */
    for (i = 0; i < 4; i++) {
        uint32_t w = 0;
        if (dmi_target_mem_read32(TGT_OB_RDPR_ADDR + (uint32_t)i * 4uL, &w) != 0) {
            return -1;
        }
        orig_ob[i * 2]     = (uint16_t)(w & 0xFFFFuL);
        orig_ob[i * 2 + 1] = (uint16_t)(w >> 16);
    }
    memcpy(ob, orig_ob, sizeof(ob));

    /* 若因读保护导致 OB 内存不可读 (全 0xFFFF / 0xE339), 从 FLASH->OBR/WPR 恢复 USER/DATA0/DATA1/WRP */
    if (ob[1] == 0xFFFFu || ob[1] == 0xE339u) {
        if (dmi_target_mem_read32(TGT_FLASH_OBR, &obr) != 0) return -1;
        if (dmi_target_mem_read32(TGT_FLASH_WPR, &wpr) != 0) return -1;
        ob[0] = ob_pack_byte(((obr & (1uL << 1)) != 0uL) ? 0x00u : 0xA5u);
        ob[1] = ob_pack_byte((uint8_t)((obr >> 2) & 0xFFuL));
        ob[2] = ob_pack_byte((uint8_t)((obr >> 10) & 0xFFuL));
        ob[3] = ob_pack_byte((uint8_t)((obr >> 18) & 0xFFuL));
        ob[4] = ob_pack_byte((uint8_t)(wpr & 0xFFuL));
        ob[5] = ob_pack_byte((uint8_t)((wpr >> 8) & 0xFFuL));
        ob[6] = ob_pack_byte((uint8_t)((wpr >> 16) & 0xFFuL));
        ob[7] = ob_pack_byte((uint8_t)((wpr >> 24) & 0xFFuL));
    }

    /* 非修复模式必须确认现有 OB 补码有效, 避免 SWD 脏数据污染 USER/DATA/WRP */
    if (!clear_wrp) {
        for (i = 0; i < 8; i++) {
            if (!ob_halfword_valid(ob[i])) return -1;
        }
    }

    if (set_rdpr) {
        ob[0] = ob_pack_byte(rdpr_byte);
    }
    if (clear_wrp) {
        /* CH32V30x OBER 擦除态为 0xC639(对应 WRP=0x39 导致半数扇区写保护); 解除保护时恢复出厂默认 */
        if (ob[1] == 0xC639u || !ob_halfword_valid(ob[1])) ob[1] = ob_pack_byte(0xBFu);
        if (ob[2] == 0xC639u || !ob_halfword_valid(ob[2])) ob[2] = ob_pack_byte(0xFFu);
        if (ob[3] == 0xC639u || !ob_halfword_valid(ob[3])) ob[3] = ob_pack_byte(0xFFu);
        ob[4] = ob_pack_byte(0xFFu);
        ob[5] = ob_pack_byte(0xFFu);
        ob[6] = ob_pack_byte(0xFFu);
        ob[7] = ob_pack_byte(0xFFu);
    }
    if (user_mask != 0u) {
        uint8_t cur_user = (uint8_t)(ob[1] & 0xFFu);
        uint8_t new_user = (uint8_t)((cur_user & (uint8_t)(~user_mask)) | (user_val & user_mask));
        ob[1] = ob_pack_byte(new_user);
    }

    /* 若目标 OB 已与当前 Flash 中内容完全一致, 跳过擦写以保护 Option Bytes 寿命 */
    if (memcmp(ob, orig_ob, sizeof(ob)) == 0) {
        return 0;
    }

    if (tgt_flash_unlock() != 0) return -1;
    if (dmi_target_mem_write32(TGT_FLASH_OBKEYR, TGT_FLASH_KEY1) != 0) return -1;
    if (dmi_target_mem_write32(TGT_FLASH_OBKEYR, TGT_FLASH_KEY2) != 0) return -1;
    if (tgt_flash_wait_bsy(200uL) != 0) return -1;

    /* 擦除选项字节 */
    if (dmi_target_mem_read32(TGT_FLASH_CTLR, &ctlr) != 0) return -1;
    ctlr |= TGT_CTLR_OBER;
    if (dmi_target_mem_write32(TGT_FLASH_CTLR, ctlr) != 0) return -1;
    ctlr |= TGT_CTLR_STRT;
    if (dmi_target_mem_write32(TGT_FLASH_CTLR, ctlr) != 0) return -1;
    if (tgt_flash_wait_bsy(500uL) != 0) return -1;

    /* 按 16-bit 半字逐项回写全部 8 个选项字节 (CH32V30x 擦除态是 0xC639 而非 0xFFFF, 必须全部写入) */
    ctlr = (ctlr & ~(TGT_CTLR_OBER | TGT_CTLR_STRT)) | TGT_CTLR_OBPG;
    if (dmi_target_mem_write32(TGT_FLASH_CTLR, ctlr) != 0) return -1;
    for (i = 0; i < 8; i++) {
        if (dmi_target_mem_write16(TGT_OB_RDPR_ADDR + (uint32_t)i * 2uL, ob[i]) != 0) {
            ctlr &= ~TGT_CTLR_OBPG;
            (void)dmi_target_mem_write32(TGT_FLASH_CTLR, ctlr);
            return -1;
        }
        if (tgt_flash_wait_bsy(500uL) != 0) {
            ctlr &= ~TGT_CTLR_OBPG;
            (void)dmi_target_mem_write32(TGT_FLASH_CTLR, ctlr);
            return -1;
        }
    }

    ctlr &= ~TGT_CTLR_OBPG;
    (void)dmi_target_mem_write32(TGT_FLASH_CTLR, ctlr);
    (void)dmi_target_mem_write32(TGT_FLASH_STATR, 0x00000034uL);

    /* 触发一次复位并停核使新选项字节立即重载进 FLASH->OBR / FLASH->WPR */
    if (dmi_ndmreset_halt() != 0) return -1;

    /* 回读 FLASH->OBR 校验写入生效 */
    if (dmi_target_mem_read32(TGT_FLASH_OBR, &obr) != 0) return -1;
    if (set_rdpr) {
        uint32_t want_rdprt = (rdpr_byte == 0xA5u) ? 0uL : 1uL;
        if (((obr >> 1) & 1uL) != want_rdprt) return -1;
    }
    if (user_mask != 0u) {
        uint8_t got_user = (uint8_t)((obr >> 2) & 0xFFuL);
        if ((got_user & user_mask) != (user_val & user_mask)) return -1;
    }
    return 0;
}

int flash_prog_disable_rdp(void)
{
    /* RDPR = 0xA5 (补码 0x5A) → 解除读保护与扇区写保护 */
    return tgt_write_option_bytes(1u, 0xA5u, 1u, 0u, 0u);
}

int flash_prog_enable_rdp(void)
{
    /* RDPR = 0x00 (补码 0xFF) → 使能读保护 (保留 USER/DATA/WRP) */
    return tgt_write_option_bytes(1u, 0x00u, 0u, 0u, 0u);
}

int flash_prog_set_rom_ram(uint8_t mode, uint8_t is_new_3bit)
{
    if (is_new_3bit) {
        /* 0x0D-18: USER[7:5] = mode[2:0] << 5 (对应 FLASH->OBR[9:7]) */
        return tgt_write_option_bytes(0u, 0u, 0u, 0xE0u, (uint8_t)((mode & 0x07u) << 5));
    }
    /* 0x0D-05: USER[7:6] = mode[1:0] << 6 (对应 FLASH->OBR[9:8]) */
    return tgt_write_option_bytes(0u, 0u, 0u, 0xC0u, (uint8_t)((mode & 0x03u) << 6));
}

int flash_prog_check_rdp_ex(uint8_t *status_out)
{
    uint32_t obr = 0, wpr = 0;
    if (dmi_target_mem_read32(TGT_FLASH_OBR, &obr) != 0) {
        if (status_out) *status_out = 0x10u;
        return -1;
    }
    if (dmi_target_mem_read32(TGT_FLASH_WPR, &wpr) != 0) {
        if (status_out) *status_out = 0x11u;
        return -1;
    }
    if (status_out) {
        uint8_t rdp = (uint8_t)((obr >> 1) & 1uL);
        uint8_t wp  = (wpr != 0xFFFFFFFFuL) ? 2u : 0u;
        *status_out = (uint8_t)(rdp | wp);
    }
    return 0;
}

/* ================================================================
 * 组 0x0E: DisableDebug — 停用目标调试会话并释放总线
 * ================================================================ */

int flash_prog_disable_debug(void)
{
    flash_prog_reset();
    (void)dmi_write_retry(DMI_DMCONTROL, 0x00000000uL, 0);
    wire_session_reset();
    g_sess.session_open = 0u;
    return 0;
}
