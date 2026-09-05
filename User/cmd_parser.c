/**
 * @file    cmd_parser.c
 * @brief   EP1 vendor 命令解析 — 官方应答格式逐条对齐命令映射表
 *
 * 已实现 (bring-up 关键路径):
 *   0x08 DMI 透传(9B 应答) / 0x0B 复位族 / 0x0C SetSpeed / 0x0D 控制族
 *   (01 版本, 02 芯片查询+attach, 04/17 ROMRAM, 06/07 QE, 13/14/15 RST,
 *    EE SDI 控制, FC/FD/FE, F8-FB 缓冲映射) / 0x11 AttachChip / 0xFF-41 复位
 * Phase 2 (烧录流水线): 0x01/0x02/0x03/0x06/0x0A/0x0E/0xFE — 目前回官方
 *   形状的最小应答, 接 ramcode 后补齐。
 */

#include "cmd_parser.h"
#include <string.h>
#include "ch32v30x_usbhs_device.h"
#include "wire_phy.h"
#include "dmi_frame.h"
#include "dma_phy.h"
#include "sdi_printf.h"

cmd_session_t g_sess;

/* 应答组装缓冲 (独立于请求缓冲, 官方为 gp-0x7ac 响应块) */
static uint8_t cmd_buf[64];

/* 目标芯片 ID 寄存器 (CH32V30x, 待硬件核对 demo 参照值 0x30700528) */
#define TARGET_CHIPID_ADDR      0x1FFFF704uL
#define TARGET_UID_ADDR         0x1FFFF7E8uL

/* ---- 应答发送: EP1 IN(原生) 或 EP3 IN(复合 WinUSB), 忙则等待 ---- */
uint8_t g_vendor_resp_ep = 1;

static void send_response(uint8_t len)
{
    uint32_t guard = 2000000uL;
    volatile uint8_t *tx_ctrl;
    volatile uint16_t *tx_len;
    UINT8 *buf;

    if (g_vendor_resp_ep == 3u) {
        tx_ctrl = &USBHSD->UEP3_TX_CTRL; tx_len = &USBHSD->UEP3_TX_LEN; buf = &Ep3Buffer[64];
    } else {
        tx_ctrl = &USBHSD->UEP1_TX_CTRL; tx_len = &USBHSD->UEP1_TX_LEN; buf = &Ep1Buffer[64];
    }
    while ((*tx_ctrl & USBHS_EP_T_RES_MASK) == USBHS_EP_T_RES_ACK) {
        if (--guard == 0uL) return;          /* 主机不取, 放弃本包 */
    }
    memcpy(buf, cmd_buf, len);
    *tx_len = len;
    *tx_ctrl = (*tx_ctrl & ~USBHS_EP_T_RES_MASK) | USBHS_EP_T_RES_ACK;
}

/* 默认应答: 4 字节 82 81 01 FF (官方 0x12D76: reply[1]=请求首字节) */
static void default_response(void)
{
    cmd_buf[0] = 0x82;
    cmd_buf[1] = 0x81;
    cmd_buf[2] = 0x01;
    cmd_buf[3] = 0xFF;
    send_response(4);
}

static void ack_response(uint8_t group, uint8_t len_echo)
{
    cmd_buf[0] = 0x82;
    cmd_buf[1] = group;
    cmd_buf[2] = len_echo;
    cmd_buf[3] = 0x01;
    send_response(4);
}

/* ================================================================
 * 组 0x08 — DMI 寄存器透传 (0x13662)
 * 请求: 81 08 06 <reg7> <data BE32> <op>
 * 应答: 82 08 06 <reg 回显> <data BE32> <dmistat>  (9B, state[0x16]=9)
 *   minichlink/openocd: rbuff[4:7]=data BE, rbuff[8]∈{2,3}=错误
 * ================================================================ */

static void handle_group_08(const uint8_t *buf, uint8_t len)
{
    uint32_t payload;
    uint8_t reg, op, dmistat = 3;
    uint32_t resp = 0;

    if (len < 9u || buf[2] != 0x06u) {           /* 官方固定 06 载荷长 */
        default_response();
        return;
    }
    reg     = buf[3];
    payload = ((uint32_t)buf[4] << 24) | ((uint32_t)buf[5] << 16) |
              ((uint32_t)buf[6] << 8)  |  (uint32_t)buf[7];
    op      = buf[8];

    if (op == DMI_OP_READ) {
        dmi_read_retry(reg, &resp, &dmistat);
    } else {
        dmi_write_retry(reg, payload, &dmistat);
        resp = payload;                          /* 官方写回显 payload */
    }

    cmd_buf[0] = 0x82;
    cmd_buf[1] = 0x08;
    cmd_buf[2] = 0x06;
    cmd_buf[3] = reg;                            /* 应答[3] 回显 reg (demo 实测) */
    cmd_buf[4] = (uint8_t)(resp >> 24);
    cmd_buf[5] = (uint8_t)(resp >> 16);
    cmd_buf[6] = (uint8_t)(resp >> 8);
    cmd_buf[7] = (uint8_t)resp;
    cmd_buf[8] = dmistat;                        /* 0=ok, 3=重试耗尽 */
    send_response(9);
}

/* ================================================================
 * 组 0x0B — Reset 族 (0x13904, 6 子命令)
 * ================================================================ */

static void handle_group_0B(const uint8_t *buf)
{
    switch (buf[3]) {
    case 0x01:                                   /* Reset: 两线 ndmreset 脉冲 */
        dmi_ndmreset_pulse();
        break;
    case 0x02:
        /* 族 2/3/7/8 专用复位, Phase 2 */
        break;
    case 0x03:
        /* 官方: 复位后按线模式归速度档 */
        wire_set_speed(WIRE_SPD_GEAR1);
        break;
    case 0x04:                                   /* RST 脚拉低 */
        board_rst_drive(0);
        break;
    case 0x05:                                   /* RST 脚释放 */
        board_rst_drive(1);
        break;
    case 0x06:                                   /* ResetB (003 族), Phase 2 */
        break;
    default:
        break;
    }
    ack_response(0x0B, buf[2]);
}

/* ================================================================
 * 组 0x0C — SetSpeed (0x13ACA): 81 0c 02 <chip> <speed>
 * DLL 语义: 1=慢档 2=中 3=快 (McuCompilerDll_使用指南 §3.3)
 * ================================================================ */

static void handle_group_0C(const uint8_t *buf)
{
    g_sess.chip_family = buf[3];
    switch (buf[4]) {
    case 1u:  wire_set_speed(WIRE_SPD_GEAR1); break;
    case 2u:  wire_set_speed(WIRE_SPD_GEAR2); break;
    case 3u:  wire_set_speed(WIRE_SPD_GEAR3); break;
    case 0xFFu: wire_set_speed(WIRE_SPD_GEAR1); break;   /* 低速标志 */
    default:  break;                                     /* 保持当前档 */
    }
    ack_response(0x0C, buf[2]);
}

/* ================================================================
 * 组 0x0D — 控制族 (0x12E0C, 二分比较链 30 子命令)
 * ================================================================ */

static uint8_t dmi_read_target_u32(uint32_t addr, uint32_t *val)
{
    return (dmi_target_mem_read32(addr, val) != 0) ? 1u : 0u;
}

/* ChipID → 官方族号: V30x(0x305/0x307...)→6; 其余 TODO 按族表 @0x1C7A8 补 */
static uint8_t chipid_to_family(uint32_t chipid)
{
    if (((chipid >> 16) & 0xFF0uL) == 0x300uL) return 6;
    return (uint8_t)(chipid >> 24);
}

static uint8_t attach_and_ident(uint32_t *chipid)
{
    if (wire_attach_verify() != WIRE_ACK) return 1;
    /* 官方激活第 5 步: dmstatus 轮询就绪后写 dmcontrol=0x80000001 (halt) */
    {
        uint32_t st = 0;
        uint8_t  i;
        for (i = 0; i < 50u; i++) {
            if (dmi_read_retry(DMI_DMSTATUS, &st, 0) == 0 && st != 0uL) break;
            Delay_Ms(2);
        }
    }
    dmi_halt_target();
    *chipid = 0;
    (void)dmi_read_target_u32(TARGET_CHIPID_ADDR, chipid);   /* 编码待验证, 失败不阻断 */
    return 0;
}

/* 返回 1=已自行应答 */
static int handle_group_0D(const uint8_t *buf, uint8_t len)
{
    uint32_t v;
    uint8_t sub = buf[3];

    switch (sub) {
    case 0x01:   /* GetDeviceVersion (0x13D3C): 清会话 + 两线初始化 */
        memset(&g_sess, 0, sizeof(g_sess));
        g_sess.hw_variant = 1;                   /* LinkE 变体 */
        wire_session_reset();
        cmd_buf[0] = 0x82; cmd_buf[1] = 0x0D; cmd_buf[2] = 0x04;
        cmd_buf[3] = 0x02; cmd_buf[4] = 0x16;    /* BCD 2.22 (对齐 v2.22 官方) */
        cmd_buf[5] = g_sess.hw_variant ? 0x12 : 0x02;
        cmd_buf[6] = 0x00;
        send_response(7);
        return 1;

    case 0x02: { /* GetLinkedMCUID / SetChipType (0x13DD8): attach + 读 chip id */
        uint32_t chipid = 0;
        if (attach_and_ident(&chipid) != 0u) {
            cmd_buf[0] = 0x82; cmd_buf[1] = 0x0D; cmd_buf[2] = 0x04;
            cmd_buf[3] = 0x00;                   /* attach 失败短应答 (官方) */
            send_response(4);
            return 1;
        }
        g_sess.session_open = 1;
        cmd_buf[0] = 0x82; cmd_buf[1] = 0x0D; cmd_buf[2] = 0x05;
        cmd_buf[3] = chipid_to_family(chipid);   /* demo 实测: 应答[3]=族号(V307=0x06) */
        cmd_buf[4] = (uint8_t)(chipid >> 24);
        cmd_buf[5] = (uint8_t)(chipid >> 16);
        cmd_buf[6] = (uint8_t)(chipid >> 8);
        cmd_buf[7] = (uint8_t)chipid;
        send_response(9);
        return 1;
    }

    case 0x04: { /* GetROMRAM 旧 (0x14090): 读目标 0x7EFFC, 应答[3]=值>>6 */
        uint32_t val = 0;
        (void)dmi_read_target_u32(0x7EFFCuL, &val);
        cmd_buf[0] = 0x82; cmd_buf[1] = 0x0D; cmd_buf[2] = 0x04;
        cmd_buf[3] = (uint8_t)(val >> 6);
        send_response(4);
        return 1;
    }

    case 0x06: { /* CheckQE (0x13B1C): 目标 0x1FFFF1B1 bit1 */
        uint32_t val = 0;
        uint8_t qe = 0;
        if (dmi_read_target_u32(0x1FFFF1B0uL, &val) == 0u)
            qe = (uint8_t)((val >> 9) & 1u);     /* bit1 of byte@1B1 */
        cmd_buf[0] = 0x82; cmd_buf[1] = 0x0D; cmd_buf[2] = 0x04;
        cmd_buf[3] = qe;
        send_response(4);
        return 1;
    }

    case 0x13: board_rst_drive(0); break;        /* SetRSTPin(0) */
    case 0x14: board_rst_drive(1); break;        /* SetRSTPin(1) */
    case 0x15: board_rst_drive(2); break;        /* SetRSTPin Hi-Z */

    case 0x17: { /* GetROMRAM 新 (0x14AD0): 读目标 0x20001802, 应答[3]=值>>5 */
        uint32_t val = 0;
        (void)dmi_read_target_u32(0x20001802uL, &val);
        cmd_buf[0] = 0x82; cmd_buf[1] = 0x0D; cmd_buf[2] = 0x04;
        cmd_buf[3] = (uint8_t)(val >> 5);
        send_response(4);
        return 1;
    }

    case 0x18:                                   /* SetROMRAM 新 = 旧05|0x80, Phase 2 */
        break;

    case 0xEE: { /* SDI 控制 (0x13BE6) */
        switch (buf[4]) {
        case 0x00:
            sdi_printf_set_enable(1);
            g_sess.sdi_fwd = 1;
            break;
        case 0x01:
            sdi_printf_set_enable(0);
            g_sess.sdi_fwd = 0;
            break;
        case 0x02: g_sess.line_mode = 0; break;  /* 2 线 */
        case 0x03: g_sess.line_mode = 1; break;  /* 1 线 */
        default: break;
        }
        break;
    }

    case 0xF8: g_sess.buf_ram0 = ((uint32_t)buf[4]<<24)|((uint32_t)buf[5]<<16)|((uint32_t)buf[6]<<8)|buf[7]; break;
    case 0xF9: g_sess.buf_ram3 = ((uint32_t)buf[4]<<24)|((uint32_t)buf[5]<<16)|((uint32_t)buf[6]<<8)|buf[7]; break;
    case 0xFA: g_sess.buf_ram2 = ((uint32_t)buf[4]<<24)|((uint32_t)buf[5]<<16)|((uint32_t)buf[6]<<8)|buf[7]; break;
    case 0xFB: g_sess.buf_ram1 = ((uint32_t)buf[4]<<24)|((uint32_t)buf[5]<<16)|((uint32_t)buf[6]<<8)|buf[7]; break;

    case 0xFC:                                   /* SetClearFlashPara */
        g_sess.clear_flash_para = buf[4];
        break;

    case 0xFD: { /* GetFlashSum (0x14B7A): attach 后读 addr 两字, 应答 8B
                    `82 0d 04 FD <b4> 00 00 00` (v2.22 无求和, b4=第一字低字节) */
        uint32_t addr = ((uint32_t)buf[5]<<24)|((uint32_t)buf[6]<<16)|
                        ((uint32_t)buf[7]<<8)|buf[8];
        uint32_t w0 = 0, w1 = 0;
        (void)attach_and_ident(&v);
        (void)dmi_read_target_u32(addr, &w0);
        (void)dmi_read_target_u32(addr + 4uL, &w1);
        cmd_buf[0] = 0x82; cmd_buf[1] = 0x0D; cmd_buf[2] = 0x04;
        cmd_buf[3] = 0xFD;
        cmd_buf[4] = (uint8_t)w0;
        cmd_buf[5] = 0; cmd_buf[6] = 0; cmd_buf[7] = 0;
        send_response(8);
        (void)w1;
        return 1;
    }

    case 0xFE: { /* 读目标 u32 (0x14ED2): 应答 7B `82 0d 07 <BE32>` */
        uint32_t addr = ((uint32_t)buf[4]<<24)|((uint32_t)buf[5]<<16)|
                        ((uint32_t)buf[6]<<8)|buf[7];
        uint32_t val = 0;
        (void)dmi_read_target_u32(addr, &val);
        cmd_buf[0] = 0x82; cmd_buf[1] = 0x0D; cmd_buf[2] = 0x07;
        cmd_buf[3] = (uint8_t)(val >> 24);
        cmd_buf[4] = (uint8_t)(val >> 16);
        cmd_buf[5] = (uint8_t)(val >> 8);
        cmd_buf[6] = (uint8_t)val;
        send_response(7);
        return 1;
    }

    default:
        break;                                   /* 落默认应答 */
    }
    return 0;
}

/* ================================================================
 * 组 0x11 — AttachChip (0x152FC): 81 11 01 <family>, 应答 20 字节
 * ================================================================ */

static void handle_group_11(const uint8_t *buf)
{
    uint32_t chipid = 0, uid_lo = 0, uid_hi = 0;

    g_sess.chip_family = buf[3];
    if (attach_and_ident(&chipid) != 0u) {
        /* 失败: 官方回 20 字节全零 (demo 实测 attach 失败=全零) */
        memset(cmd_buf, 0, 20);
        cmd_buf[0] = 0x82; cmd_buf[1] = 0x11; cmd_buf[2] = 0x14;
        send_response(20);
        return;
    }
    (void)dmi_read_target_u32(TARGET_UID_ADDR, &uid_lo);
    (void)dmi_read_target_u32(TARGET_UID_ADDR + 4uL, &uid_hi);

    memset(cmd_buf, 0, 20);
    cmd_buf[0] = 0x82; cmd_buf[1] = 0x11; cmd_buf[2] = 0x14;
    /* UID 两个 LE u32 @ [4..11] (上位机 C# 解析位置) */
    cmd_buf[4]  = (uint8_t)uid_lo;  cmd_buf[5]  = (uint8_t)(uid_lo >> 8);
    cmd_buf[6]  = (uint8_t)(uid_lo >> 16); cmd_buf[7] = (uint8_t)(uid_lo >> 24);
    cmd_buf[8]  = (uint8_t)uid_hi;  cmd_buf[9]  = (uint8_t)(uid_hi >> 8);
    cmd_buf[10] = (uint8_t)(uid_hi >> 16); cmd_buf[11] = (uint8_t)(uid_hi >> 24);
    /* ChipID BE32 @ [16..19] */
    cmd_buf[16] = (uint8_t)(chipid >> 24);
    cmd_buf[17] = (uint8_t)(chipid >> 16);
    cmd_buf[18] = (uint8_t)(chipid >> 8);
    cmd_buf[19] = (uint8_t)chipid;
    send_response(20);
}

/* ================================================================
 * 主分发 (官方 0x12CAA)
 * ================================================================ */

void cmd_parser_process(uint8_t *buf, uint8_t len)
{
    uint8_t group;

    if (len < 2u) return;
    if (buf[0] != 0x81u) return;                 /* EP1 只认 0x81 前缀 */

    group = buf[1];

    switch (group) {
    case 0x01:  ack_response(0x01, buf[2]); break;      /* Phase 2: 烧录区域 */
    case 0x02:  ack_response(0x02, buf[2]); break;      /* Phase 2: ramcode 流水线 */
    case 0x03:  ack_response(0x03, buf[2]); break;      /* Phase 2: 读内存泵 */
    case 0x06:  ack_response(0x06, buf[2]); break;      /* Phase 2: 读写保护 */
    case 0x08:  handle_group_08(buf, len); return;
    case 0x0A:  ack_response(0x0A, buf[2]); break;      /* 官方亦为死命令 */
    case 0x0B:  handle_group_0B(buf); return;
    case 0x0C:  handle_group_0C(buf); return;
    case 0x0D:  if (handle_group_0D(buf, len)) return;
                default_response();           /* 官方: 未命中子命令 → 82 81 01 FF */
                return;
    case 0x0E:  ack_response(0x0E, buf[2]); break;      /* Phase 2: DisableDebug */
    case 0x11:  handle_group_11(buf); return;
    case 0xFE:  ack_response(0xFE, buf[2]); break;      /* Phase 2: 加解密 */
    case 0xFF:
        if (buf[3] == 0x41u) {                          /* 模式切换 → 软复位 */
            /* 官方: 置标志 + 0xBEEF0080 → PFIC_CFGR (0xE000E048) */
            *(volatile uint32_t *)0xE000E048 = 0xBEEF0080uL;
            return;                                     /* 不应答 (设备复位) */
        }
        ack_response(0xFF, buf[2]);
        return;
    default:
        default_response();
        return;
    }
}
