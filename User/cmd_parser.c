/**
 * @file    cmd_parser.c
 * @brief   EP1 vendor 命令解析 — 官方应答格式逐条对齐命令映射表
 *
 * Phase 1 (bring-up 关键路径):
 *   0x08 DMI 透传(9B 应答) / 0x0B 复位族 / 0x0C SetSpeed / 0x0D 控制族
 *   (01 版本, 02 芯片查询+attach, 04/17 ROMRAM, 06/07 QE, 13/14/15 RST,
 *    EE SDI 控制, F0 内存访问 A/B 开关, FC/FD/FE, F8-FB 缓冲映射) /
 *   0x11 AttachChip / 0xFF-41 复位
 * Phase 2 (烧录流水线):
 *   0x01 SetWriteRegion / 0x02 Ramcode+Erase+Program+ReadPump /
 *   0x03 SetReadRegion / 0x06 RDP 保护 / 0x0A SetWriteRegionShort /
 *   0x0E DisableDebug
 */

#include "cmd_parser.h"
#include <string.h>
#include "usb_transport.h"
#include "wire_phy.h"
#include "dmi_frame.h"
#include "dma_phy.h"
#include "sdi_printf.h"
#include "flash_prog.h"

cmd_session_t g_sess;

/* 应答组装缓冲 (独立于请求缓冲, 官方为 gp-0x7ac 响应块) */
static uint8_t cmd_buf[64];

/* 目标芯片 ID 寄存器: CH32V30x 标准 ESIG=0x1FFFF704 (0x30700528),
 * 官方固件反汇编读取 0x1FFFF300; 先读 0x1FFFF704, 失败或全0/全F 回退 0x1FFFF300 */
#define TARGET_CHIPID_ADDR          0x1FFFF704uL
#define TARGET_CHIPID_FALLBACK_ADDR 0x1FFFF300uL
#define TARGET_UID_ADDR             0x1FFFF7E8uL

/* ---- 应答发送: EP1 IN(原生) 或 EP3 IN(复合 WinUSB), TIM2 硬件超时防死等 ---- */
uint8_t g_vendor_resp_ep = 1;

static uint32_t read_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8)  |  (uint32_t)p[3];
}

static void send_response(uint8_t len)
{
    tim_timeout_t to;
    uint8_t ep = (g_vendor_resp_ep >= 1u && g_vendor_resp_ep <= 3u) ? g_vendor_resp_ep : 1u;

    tim_timeout_start_ms(&to, 50u);
    while (!usb_transport_ep_tx_ready(ep)) {
        if (tim_timeout_expired(&to)) return; /* 主机 50ms 不取, 放弃本包 */
    }
    usb_transport_ep_send(ep, cmd_buf, (uint16_t)len);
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
    (void)len_echo;
    cmd_buf[0] = 0x82;
    cmd_buf[1] = group;
    cmd_buf[2] = 0x01;
    cmd_buf[3] = 0x01;
    send_response(4);
}

static void status_response(uint8_t group, uint8_t len_echo, uint8_t status)
{
    (void)len_echo;
    cmd_buf[0] = 0x82;
    cmd_buf[1] = group;
    cmd_buf[2] = 0x01;
    cmd_buf[3] = status;
    send_response(4);
}

/* ================================================================
 * 组 0x01 / 0x0A — 设置写入区域 (base BE32 + len BE32)
 * 请求: 81 01 08 <addr BE32> <len BE32>
 * ================================================================ */

static void handle_group_01_0A(const uint8_t *buf, uint8_t len, uint8_t is_short)
{
    uint8_t group = is_short ? 0x0Au : 0x01u;
    int rc = -1;

    if (len >= 11u) {
        uint32_t base = read_be32(&buf[3]);
        uint32_t size = read_be32(&buf[7]);
        rc = flash_prog_set_region(base, size, g_sess.chip_family, is_short);
    }
    status_response(group, buf[2], (rc == 0) ? 0x01u : 0xFFu);
}

/* ================================================================
 * 组 0x02 — 烧录流水线控制 (01 全擦 / 02..04 写 / 05 收 ramcode /
 *           06,0C 读泵 / 07 装 ramcode / 08..0B 结束复位)
 * ================================================================ */

static void handle_group_02(const uint8_t *buf, uint8_t len)
{
    uint8_t sub;
    int rc = 0;

    if (len < 4u) {
        default_response();
        return;
    }
    sub = buf[3];

    switch (sub) {
    case 0x01u:
        rc = flash_prog_mass_erase();
        break;
    case 0x02u:
        rc = flash_prog_begin_write(g_sess.chip_family, 0u);
        break;
    case 0x03u:
    case 0x04u:
        rc = flash_prog_begin_write(g_sess.chip_family, 1u);
        break;
    case 0x05u:
        rc = flash_prog_begin_ramcode_rx();
        break;
    case 0x06u:
        rc = flash_prog_begin_read_pump(0u);
        break;
    case 0x0Cu:
        rc = flash_prog_begin_read_pump(1u);
        break;
    case 0x07u:
        rc = flash_prog_commit_ramcode(g_sess.chip_family);
        break;
    case 0x08u:
    case 0x09u:
    case 0x0Au:
    case 0x0Bu:
        flash_prog_reset();
        rc = 0;
        break;
    default:
        rc = -1;
        break;
    }
    status_response(0x02u, buf[2], (rc == 0) ? sub : 0xFFu);
}

/* ================================================================
 * 组 0x03 — 设置读取区域 (base BE32 + len BE32)
 * 请求: 81 03 08 <addr BE32> <len BE32>
 * ================================================================ */

static void handle_group_03(const uint8_t *buf, uint8_t len)
{
    int rc = -1;

    if (len >= 11u) {
        uint32_t base = read_be32(&buf[3]);
        uint32_t size = read_be32(&buf[7]);
        rc = flash_prog_set_read_region(base, size);
    }
    status_response(0x03u, buf[2], (rc == 0) ? 0x01u : 0xFFu);
}

/* ================================================================
 * 组 0x06 — 读写保护 (01 查 / 02 解 / 03 设 / 04 扩展查)
 * ================================================================ */

static void handle_group_06(const uint8_t *buf, uint8_t len)
{
    uint8_t sub;
    int rc;

    if (len < 4u) {
        default_response();
        return;
    }
    sub = buf[3];

    switch (sub) {
    case 0x01u:
        rc = flash_prog_check_rdp();
        status_response(0x06u, buf[2], (rc >= 0) ? (uint8_t)rc : 0xFFu);
        break;
    case 0x02u:
        rc = flash_prog_disable_rdp();
        status_response(0x06u, buf[2], (rc == 0) ? 0x02u : 0xFFu);
        break;
    case 0x03u:
        rc = flash_prog_enable_rdp();
        status_response(0x06u, buf[2], (rc == 0) ? 0x03u : 0xFFu);
        break;
    case 0x04u: {
        uint8_t st = 0;
        rc = flash_prog_check_rdp_ex(&st);
        g_sess.mcu_cfg[0] = st;
        status_response(0x06u, 1u, (rc == 0) ? st : 0xFFu);
        break;
    }
    default:
        default_response();
        break;
    }
}

/* ================================================================
 * 组 0x0E — DisableDebug (关闭目标调试口)
 * ================================================================ */

static void handle_group_0E(const uint8_t *buf, uint8_t len)
{
    int rc;
    if (len < 3u) {
        default_response();
        return;
    }
    rc = flash_prog_disable_debug();
    status_response(0x0Eu, buf[2], (rc == 0) ? 0x01u : 0xFFu);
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
    payload = read_be32(&buf[4]);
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

static void handle_group_0B(const uint8_t *buf, uint8_t len)
{
    if (len < 4u) {
        default_response();
        return;
    }
    switch (buf[3]) {
    case 0x01:                                   /* Reset: 两线 ndmreset 脉冲 */
        dmi_invalidate_cache();
        wire_set_g0_profile(0u);
        dmi_ndmreset_pulse();
        break;
    case 0x02:
        /* 族 2/3/7/8 专用复位: 执行 ndmreset + halt */
        dmi_invalidate_cache();
        wire_set_g0_profile(0u);
        dmi_ndmreset_halt();
        break;
    case 0x03:
        /* 官方: 复位后按线模式归速度档 */
        wire_set_speed(WIRE_SPD_GEAR1);
        break;
    case 0x04:                                   /* RST 脚拉低 */
        dmi_invalidate_cache();
        board_rst_drive(0);
        break;
    case 0x05:                                   /* RST 脚释放 */
        dmi_invalidate_cache();
        board_rst_drive(1);
        break;
    case 0x06:                                   /* ResetB (003 族) */
        dmi_invalidate_cache();
        dmi_ndmreset_pulse();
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

static void handle_group_0C(const uint8_t *buf, uint8_t len)
{
    if (len < 5u) {
        default_response();
        return;
    }
    g_sess.chip_family = buf[3];
    /* 官方 WCH 线协议语义 (wlink 实测): 1=High(6MHz), 2=Medium(4MHz), 3=Low(400kHz) */
    switch (buf[4]) {
    case 0u:
    case 1u:
    case 4u:  wire_set_speed(WIRE_SPD_GEAR0); break;     /* High / 超高速 nop 档 */
    case 2u:  wire_set_speed(WIRE_SPD_GEAR2); break;     /* Medium */
    case 3u:
    case 0xFFu: wire_set_speed(WIRE_SPD_GEAR1); break;   /* Low */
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

/* ChipID → 官方族号: V30x(0x305x/0x307x)→6, V20x(0x20xx)→5, V003(0x003x)→9 */
static uint8_t chipid_to_family(uint32_t chipid)
{
    uint32_t hi16 = (chipid >> 16) & 0xFFFFuL;
    if ((hi16 & 0xFF00uL) == 0x3000uL) return 6u;
    if ((hi16 & 0xFF00uL) == 0x2000uL) return 5u;
    if ((hi16 & 0xFF00uL) == 0x0000uL && chipid != 0uL) return 9u;
    return (uint8_t)(chipid >> 24);
}

static uint8_t attach_and_ident(uint32_t *chipid)
{
    tim_timeout_t to;
    uint8_t saved_gear = wire_get_speed();

    dmi_invalidate_cache();
    if (wire_attach_verify_family(g_sess.chip_family) != WIRE_ACK) {
        wire_set_speed(saved_gear);
        return 1;
    }
    /* 官方激活第 5 步: dmstatus 轮询就绪 (TIM2 100ms 超时) 后 halt */
    tim_timeout_start_ms(&to, 100u);
    while (!tim_timeout_expired(&to)) {
        uint32_t st = 0;
        if (dmi_read_retry(DMI_DMSTATUS, &st, 0) == 0 && st != 0uL) break;
        Delay_Ms(2);
    }
    dmi_halt_target();
    {
        uint32_t acs = 0uL;
        if (dmi_read_retry(DMI_ABSTRACTCS, &acs, 0) == 0 && (acs & (1uL << 12)) != 0uL) {
            /* 若目标上次残留 busy=1, 先发一次 ndmreset 恢复调试模块 */
            (void)dmi_ndmreset_pulse();
            dmi_halt_target();
        }
    }
    *chipid = 0;
    {
        int tries;
        for (tries = 0; tries < 3; tries++) {
            if (dmi_read_target_u32(TARGET_CHIPID_ADDR, chipid) == 0u &&
                *chipid != 0uL && *chipid != 0xFFFFFFFFuL && *chipid != 0xE339E339uL) {
                break;
            }
            (void)dmi_write_retry(DMI_ABSTRACTCS, 0x00000700uL, 0);
        }
    }
    if (*chipid == 0uL || *chipid == 0xFFFFFFFFuL || *chipid == 0xE339E339uL) {
        (void)dmi_read_target_u32(TARGET_CHIPID_FALLBACK_ADDR, chipid);
    }
    if (*chipid == 0uL || *chipid == 0xFFFFFFFFuL || *chipid == 0xE339E339uL) {
        wire_set_speed(saved_gear);
        return 1;
    }
    if (((*chipid >> 24) & 0xFFuL) == 0x30uL && dmi_boost_target_hsi_pll_72m() == 0) {
        wire_set_g0_profile(1u);
    } else {
        wire_set_g0_profile(0u);
    }
    wire_set_speed(saved_gear);
    return 0;
}

/* 返回 1=已自行应答 */
static int handle_group_0D(const uint8_t *buf, uint8_t len)
{
    uint32_t v;
    uint8_t sub;

    if (len < 4u) return 0;
    sub = buf[3];

    switch (sub) {
    case 0x01:   /* GetDeviceVersion (0x13D3C): 清会话 + 两线/烧录流水线初始化 */
        memset(&g_sess, 0, sizeof(g_sess));
        g_sess.hw_variant = 1;                   /* LinkE 变体 */
        wire_session_reset();
        dmi_invalidate_cache();
        flash_prog_reset();
        sdi_printf_set_enable(0u);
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
        g_sess.chip_family  = chipid_to_family(chipid);
        cmd_buf[0] = 0x82; cmd_buf[1] = 0x0D; cmd_buf[2] = 0x05;
        cmd_buf[3] = g_sess.chip_family;         /* demo 实测: 应答[3]=族号(V307=0x06) */
        cmd_buf[4] = (uint8_t)(chipid >> 24);
        cmd_buf[5] = (uint8_t)(chipid >> 16);
        cmd_buf[6] = (uint8_t)(chipid >> 8);
        cmd_buf[7] = (uint8_t)chipid;
        send_response(8);
        return 1;
    }

    case 0x04: { /* GetChipRomRamSplit: 读 FLASH->OBR (0x4002201C) bits[9:8], 官方应答 4B: 82 0D 01 <mode> */
        uint32_t obr = 0;
        (void)dmi_read_target_u32(0x4002201CuL, &obr);
        cmd_buf[0] = 0x82; cmd_buf[1] = 0x0D; cmd_buf[2] = 0x01;
        cmd_buf[3] = (uint8_t)((obr >> 8) & 0x03uL);
        send_response(4);
        return 1;
    }

    case 0x05: { /* SetROMRAM 旧 (0x140D2): 81 0D 02 05 <mode[1:0]>, 写 USER[7:6] */
        int rc = -1;
        if (len >= 5u) {
            rc = flash_prog_set_rom_ram((uint8_t)(buf[4] & 0x03u), 0u);
        }
        status_response(0x0Du, 1u, (rc == 0) ? 0x05u : 0xFFu);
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

    case 0x17: { /* GetROMRAM 新 (0x14AD0): 读 FLASH->OBR (0x4002201C) bits[9:7] (= USER[7:5]) */
        uint32_t obr = 0;
        (void)dmi_read_target_u32(0x4002201CuL, &obr);
        cmd_buf[0] = 0x82; cmd_buf[1] = 0x0D; cmd_buf[2] = 0x04;
        cmd_buf[3] = (uint8_t)((obr >> 7) & 0x07uL);
        send_response(4);
        return 1;
    }

    case 0x18: { /* SetROMRAM 新 (0x14AEA): 81 0D 02 18 <mode[2:0]>, 写 USER[7:5] */
        int rc = -1;
        if (len >= 5u) {
            rc = flash_prog_set_rom_ram((uint8_t)(buf[4] & 0x07u), 1u);
        }
        status_response(0x0Du, 1u, (rc == 0) ? 0x18u : 0xFFu);
        return 1;
    }

    case 0xEE: { /* SDI 控制 (0x13BE6) */
        if (len < 5u) break;
        switch (buf[4]) {
        case 0x00:
            sdi_printf_set_enable(1);
            g_sess.sdi_fwd = 1;
            (void)dmi_resume_target();           /* 恢复目标运行以便输出 SDI printf */
            break;
        case 0x01:
            sdi_printf_set_enable(0);
            g_sess.sdi_fwd = 0;
            break;
        case 0x02: g_sess.line_mode = 0; break;  /* 2 线 */
        case 0x03: g_sess.line_mode = 1; break;  /* 1 线 */
        default: break;
        }
        status_response(0x0Du, 1u, 0xEEu);
        return 1;
    }

    case 0xF0: { /* 调试扩展 (官方未用子命令): 运行时内存访问 A/B 开关
                  * 请求: 81 0D 02 F0 <mode> (0=Spec 0x02200000, 1=GPR+Progbuf, 0xFF=仅查询)
                  * 应答: 82 0D 03 F0 <当前模式> <last_err> */
        if (len >= 5u && buf[4] <= 1u) {
            g_dmi_mem_mode = buf[4];
        }
        cmd_buf[0] = 0x82; cmd_buf[1] = 0x0D; cmd_buf[2] = 0x03;
        cmd_buf[3] = 0xF0;
        cmd_buf[4] = g_dmi_mem_mode;
        cmd_buf[5] = flash_prog_last_error();
        send_response(6);
        return 1;
    }

    case 0xF1: { /* 调试扩展: 线层空闲电平 + 单次 wire_read 探针 */
        uint8_t addr = (len >= 5u) ? buf[4] : DMI_DMSTATUS;
        uint8_t diag[12];
        wire_diag_probe(addr, diag);
        cmd_buf[0] = 0x82; cmd_buf[1] = 0x0D; cmd_buf[2] = 13u;
        cmd_buf[3] = 0xF1;
        memcpy(&cmd_buf[4], diag, 12u);
        send_response(16);
        return 1;
    }

    case 0xF2: { /* 调试扩展: Gear 0 实时时序标定 (pp, turn, rx_hi, rx_lo, pair_gap[, inter_gap, flags]) */
        if (len >= 9u) {
            g_g0_pp_loops        = buf[4];
            g_g0_turn_loops      = buf[5];
            g_g0_rx_hi_loops     = buf[6];
            g_g0_rx_lo_loops     = buf[7];
            g_g0_pair_gap_loops  = buf[8];
            g_g0_inter_gap_loops = (len >= 10u) ? buf[9]  : buf[8];
            g_g0_burst_flags     = (len >= 11u) ? buf[10] : 0u;
        }
        cmd_buf[0] = 0x82; cmd_buf[1] = 0x0D; cmd_buf[2] = 8u;
        cmd_buf[3] = 0xF2;
        cmd_buf[4] = g_g0_pp_loops;
        cmd_buf[5] = g_g0_turn_loops;
        cmd_buf[6] = g_g0_rx_hi_loops;
        cmd_buf[7] = g_g0_rx_lo_loops;
        cmd_buf[8] = g_g0_pair_gap_loops;
        cmd_buf[9] = g_g0_inter_gap_loops;
        cmd_buf[10] = g_g0_burst_flags;
        send_response(11);
        return 1;
    }

    case 0xF8: if (len >= 8u) g_sess.buf_ram0 = read_be32(&buf[4]); break;
    case 0xF9: if (len >= 8u) g_sess.buf_ram3 = read_be32(&buf[4]); break;
    case 0xFA: if (len >= 8u) g_sess.buf_ram2 = read_be32(&buf[4]); break;
    case 0xFB: if (len >= 8u) g_sess.buf_ram1 = read_be32(&buf[4]); break;

    case 0xFC:                                   /* SetClearFlashPara */
        if (len >= 5u) g_sess.clear_flash_para = buf[4];
        break;

    case 0xFD: { /* GetFlashSum (0x14B7A): attach 后读 addr 两字, 应答 8B
                    `82 0d 04 FD <b4> 00 00 00` (v2.22 无求和, b4=第一字低字节) */
        uint32_t addr, w0 = 0, w1 = 0;
        if (len < 9u) return 0;
        addr = read_be32(&buf[5]);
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

    case 0xF3: { /* USB 双模查询/切换: 81 0D 02 F3 <0=RV_FS | 1=DAP_HS | 0xFF=query> */
        uint8_t cur = usb_transport_get_mode();
        if (len >= 5u && (buf[4] == USB_MODE_RV_FS || buf[4] == USB_MODE_DAP_HS_WINUSB)) {
            uint8_t target = buf[4];
            cmd_buf[0] = 0x82; cmd_buf[1] = 0x0D; cmd_buf[2] = 0x02;
            cmd_buf[3] = 0xF3; cmd_buf[4] = target;
            send_response(5);
            if (target != cur) {
                usb_transport_switch_mode_and_reset(target);
            }
            return 1;
        }
        cmd_buf[0] = 0x82; cmd_buf[1] = 0x0D; cmd_buf[2] = 0x02;
        cmd_buf[3] = 0xF3; cmd_buf[4] = cur;
        send_response(5);
        return 1;
    }

    case 0xFE: { /* 读目标 u32 (0x14ED2): 应答 7B `82 0d 07 <BE32>` */
        uint32_t addr, val = 0;
        if (len < 8u) return 0;
        addr = read_be32(&buf[4]);
        (void)dmi_read_target_u32(addr, &val);
        cmd_buf[0] = 0x82; cmd_buf[1] = 0x0D; cmd_buf[2] = 0x07;
        cmd_buf[3] = (uint8_t)(val >> 24);
        cmd_buf[4] = (uint8_t)(val >> 16);
        cmd_buf[5] = (uint8_t)(val >> 8);
        cmd_buf[6] = (uint8_t)val;
        send_response(7);
        return 1;
    }

    case 0xFF: /* OptEnd / Detach: 官方应答 82 0D 01 FF */
        flash_prog_reset();
        sdi_printf_set_enable(0u);
        g_sess.sdi_fwd = 0u;
        cmd_buf[0] = 0x82; cmd_buf[1] = 0x0D; cmd_buf[2] = 0x01; cmd_buf[3] = 0xFF;
        send_response(4);
        return 1;

    default:
        break;                                   /* 落默认应答 */
    }
    return 0;
}

/* ================================================================
 * 组 0x11 — AttachChip (0x152FC): 81 11 01 <family>, 应答 20 字节
 * ================================================================ */

static void handle_group_11(const uint8_t *buf, uint8_t len)
{
    uint32_t chipid = 0, flash_sz = 0, uid_lo = 0, uid_hi = 0, uid_ex = 0;

    if (len < 4u) {
        default_response();
        return;
    }
    g_sess.chip_family = buf[3];
    if (attach_and_ident(&chipid) != 0u) {
        memset(cmd_buf, 0, 20);
        send_response(20);
        return;
    }
    (void)dmi_read_target_u32(0x1FFFF7E0uL, &flash_sz);
    (void)dmi_read_target_u32(TARGET_UID_ADDR, &uid_lo);
    (void)dmi_read_target_u32(TARGET_UID_ADDR + 4uL, &uid_hi);
    (void)dmi_read_target_u32(TARGET_UID_ADDR + 8uL, &uid_ex);

    /* 官方 v2.22 实测 20B 格式:
     * [0..1]=FF FF, [2..3]=FlashSize_KB(BE16), [4..11]=UID(LE32+LE32),
     * [12..15]=UID_EX(LE32), [16..19]=ChipID(BE32) */
    memset(cmd_buf, 0, 20);
    cmd_buf[0]  = 0xFFu;
    cmd_buf[1]  = 0xFFu;
    cmd_buf[2]  = (uint8_t)((flash_sz >> 8) & 0xFFuL);
    cmd_buf[3]  = (uint8_t)(flash_sz & 0xFFuL);
    cmd_buf[4]  = (uint8_t)uid_lo;  cmd_buf[5]  = (uint8_t)(uid_lo >> 8);
    cmd_buf[6]  = (uint8_t)(uid_lo >> 16); cmd_buf[7] = (uint8_t)(uid_lo >> 24);
    cmd_buf[8]  = (uint8_t)uid_hi;  cmd_buf[9]  = (uint8_t)(uid_hi >> 8);
    cmd_buf[10] = (uint8_t)(uid_hi >> 16); cmd_buf[11] = (uint8_t)(uid_hi >> 24);
    cmd_buf[12] = (uint8_t)uid_ex;  cmd_buf[13] = (uint8_t)(uid_ex >> 8);
    cmd_buf[14] = (uint8_t)(uid_ex >> 16); cmd_buf[15] = (uint8_t)(uid_ex >> 24);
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

    if (len < 3u) return;
    if (buf[0] != 0x81u) return;                 /* EP1 只认 0x81 前缀 */

    group = buf[1];

    switch (group) {
    case 0x01:  handle_group_01_0A(buf, len, 0u); return;
    case 0x02:  handle_group_02(buf, len); return;
    case 0x03:  handle_group_03(buf, len); return;
    case 0x06:  handle_group_06(buf, len); return;
    case 0x08:  handle_group_08(buf, len); return;
    case 0x0A:  handle_group_01_0A(buf, len, 1u); return;
    case 0x0B:  handle_group_0B(buf, len); return;
    case 0x0C:  handle_group_0C(buf, len); return;
    case 0x0D:  if (handle_group_0D(buf, len)) return;
                default_response();           /* 官方: 未命中子命令 → 82 81 01 FF */
                return;
    case 0x0E:  handle_group_0E(buf, len); return;
    case 0x11:  handle_group_11(buf, len); return;
    case 0xFE:  ack_response(0xFE, buf[2]); break;      /* 加解密暂保留最小应答 */
    case 0xFF:
        if (len >= 4u && buf[3] == 0x41u) {             /* 模式切换 (wlink mode-switch): 0x8010 FS ↔ 0x8012 HS WinUSB */
            uint8_t next_mode = (usb_transport_get_mode() == USB_MODE_RV_FS)
                                ? USB_MODE_DAP_HS_WINUSB
                                : USB_MODE_RV_FS;
            usb_transport_switch_mode_and_reset(next_mode);
            return;                                     /* 不应答 (设备复位重枚举) */
        }
        ack_response(0xFF, buf[2]);
        return;
    default:
        default_response();
        return;
    }
}
