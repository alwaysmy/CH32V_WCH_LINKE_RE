/**
 * @file    dap_handler.c
 * @brief   CMSIS-DAP v1 — 服务 OpenOCD/wlink 等 DAP 主机
 *
 * 请求字节位序按 ARM CMSIS-DAP 规范修正 (旧版把 APnDP/RnW 放在 bit2/3 是错的):
 *   bit0=APnDP, bit1=RnW, bit2=A[2], bit3=A[3], bit4=mode
 * 补齐 OpenOCD 连接序列必需的 DAP_TransferConfigure/SWJ_Clock/SWJ_Sequence。
 * DAP_TransferBlock 按 16bit count 解析 (旧版错用 Transfer 解析器)。
 *
 * DAP(SWD 寄存器模型) → WCH DMI 的映射是近似桥接: DP IDCODE/CTRL 用合成值,
 * AP 访问映射到 DM data0/abstract。OpenOCD 完整打通需 Phase 2 对 wlink.c
 * 的 DAP 流逐条对齐; 当前目标是枚举+Connect+Transfer 不挂。
 */

#include "dap_handler.h"
#include <string.h>
#include "wire_phy.h"
#include "dmi_frame.h"

/* ---- 标准 CMSIS-DAP v1 命令 ID (与根文档/规范一致) ---- */
#define DAP_INFO                0x00u
#define DAP_HOST_STATUS         0x01u
#define DAP_CONNECT             0x02u
#define DAP_DISCONNECT          0x03u
#define DAP_TRANSFER_CONFIGURE  0x04u
#define DAP_TRANSFER            0x05u
#define DAP_TRANSFER_BLOCK      0x06u
#define DAP_TRANSFER_ABORT      0x07u
#define DAP_WRITE_ABORT         0x08u
#define DAP_DELAY               0x09u
#define DAP_RESET_TARGET        0x0Au
#define DAP_SWJ_PINS            0x10u
#define DAP_SWJ_CLOCK           0x11u
#define DAP_SWJ_SEQUENCE        0x12u
#define DAP_SWD_CONFIGURE       0x13u

/* 传输请求位 (规范) */
#define TR_APnDP                (1u << 0)
#define TR_RnW                  (1u << 1)

#define DAP_TRANSFER_OK         1u
#define DAP_TRANSFER_WAIT       2u
#define DAP_TRANSFER_FAULT      4u

#define DAP_PACKET_SIZE         64u

static uint8_t dap_mode = 0;        /* 0=未连 1=SWD */
static uint32_t dap_clock_hz = 1000000uL;

/* ---- DP/AP → DMI 桥接 ---- */

static uint8_t swd_reg_read(uint8_t tr, uint32_t *data)
{
    uint8_t ap = (tr & TR_APnDP) ? 1u : 0u;
    uint8_t a  = (uint8_t)((tr >> 2) & 3u);

    if (!ap) {
        switch (a) {
        case 0u:                    /* IDCODE — 合成值, TODO: 上板核对 */
            *data = 0x1B7077C3uL;
            return DAP_TRANSFER_OK;
        case 4u:                    /* CTRL/STAT → dmstatus */
            if (dmi_read_retry(DMI_DMSTATUS, data, 0) != 0u) return DAP_TRANSFER_FAULT;
            return DAP_TRANSFER_OK;
        default:
            *data = 0;
            return DAP_TRANSFER_OK;
        }
    }
    switch (a) {
    case 0u: *data = 0; return DAP_TRANSFER_OK;                 /* CSW */
    case 1u:                                                    /* TAR → data0 */
    case 3u:                                                    /* DRW → data0 */
        if (dmi_read_retry(DMI_DATA0, data, 0) != 0u) return DAP_TRANSFER_FAULT;
        return DAP_TRANSFER_OK;
    default:
        *data = 0;
        return DAP_TRANSFER_OK;
    }
}

static uint8_t swd_reg_write(uint8_t tr, uint32_t data)
{
    uint8_t ap = (tr & TR_APnDP) ? 1u : 0u;
    uint8_t a  = (uint8_t)((tr >> 2) & 3u);

    if (!ap) {
        if (a == 4u && (data & 0x80000000uL)) {              /* CTRL/STAT haltreq */
            if (dmi_write_retry(DMI_DMCONTROL, data | 1uL, 0) != 0u) return DAP_TRANSFER_FAULT;
        }
        return DAP_TRANSFER_OK;
    }
    switch (a) {
    case 1u:                                                    /* TAR */
    case 3u:                                                    /* DRW */
        if (dmi_write_retry(DMI_DATA0, data, 0) != 0u) return DAP_TRANSFER_FAULT;
        return DAP_TRANSFER_OK;
    default:
        return DAP_TRANSFER_OK;
    }
}

/* ---- DAP_Transfer ---- */

static void handle_transfer(const uint8_t *req, uint8_t req_len,
                            uint8_t *resp, uint8_t *resp_len)
{
    uint8_t count = req[2];
    const uint8_t *p = &req[3];
    const uint8_t *end = req + req_len;
    uint8_t done = 0, last_ack = DAP_TRANSFER_OK;
    uint8_t *rd = &resp[3];                  /* CMSIS-DAP: [echo][count][status][data] */
    uint8_t i;

    for (i = 0; i < count && p < end; i++) {
        uint8_t tr = *p++;
        uint32_t data = 0;
        uint8_t ack;

        if (!(tr & TR_RnW)) {
            if (p + 4u > end) break;
            data = (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                   ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
            p += 4;
            ack = swd_reg_write(tr, data);
        } else {
            ack = swd_reg_read(tr, &data);
            if (ack == DAP_TRANSFER_OK && (rd + 4u) <= resp + DAP_PACKET_SIZE) {
                rd[0] = (uint8_t)data;          rd[1] = (uint8_t)(data >> 8);
                rd[2] = (uint8_t)(data >> 16);  rd[3] = (uint8_t)(data >> 24);
                rd += 4;
            }
        }
        last_ack = ack;
        done++;
        if (ack != DAP_TRANSFER_OK) break;
    }

    /* CMSIS-DAP v1 应答: [0]=echo(dap_process 已置), [1]=count, [2]=final ACK, [3..]=data
     * 官方 0x181FE: count/status 写在包基址+1/+2, 与 echo 在位一致 */
    resp[1] = done;
    resp[2] = last_ack;
    *resp_len = (uint8_t)(3u + (uint32_t)(rd - &resp[3]));
}

/* ---- DAP_TransferBlock: [2..3]=count LE16, [4]=request, [5..] 数据 ---- */

static void handle_transfer_block(const uint8_t *req, uint8_t req_len,
                                  uint8_t *resp, uint8_t *resp_len)
{
    uint16_t count = (uint16_t)(req[2] | ((uint16_t)req[3] << 8));
    uint8_t tr = req[4];
    const uint8_t *p = &req[5];
    const uint8_t *end = req + req_len;
    uint16_t done = 0;
    uint8_t last_ack = DAP_TRANSFER_OK;
    uint8_t *rd = &resp[4];                      /* 应答: echo|count16|ack|data */
    uint16_t i;

    for (i = 0; i < count && p < end; i++) {
        uint32_t data = 0;
        uint8_t ack;
        if (!(tr & TR_RnW)) {
            if (p + 4u > end) break;
            data = (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                   ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
            p += 4;
            ack = swd_reg_write(tr, data);
        } else {
            ack = swd_reg_read(tr, &data);
            if (ack == DAP_TRANSFER_OK && (rd + 4u) <= resp + DAP_PACKET_SIZE) {
                rd[0] = (uint8_t)data;          rd[1] = (uint8_t)(data >> 8);
                rd[2] = (uint8_t)(data >> 16);  rd[3] = (uint8_t)(data >> 24);
                rd += 4;
            }
        }
        last_ack = ack;
        done++;
        if (ack != DAP_TRANSFER_OK) break;
    }

    /* CMSIS-DAP v1 应答: [0]=echo, [1..2]=count LE16, [3]=final ACK, [4..]=read data */
    resp[1] = (uint8_t)done;
    resp[2] = (uint8_t)(done >> 8);
    resp[3] = last_ack;
    *resp_len = (uint8_t)(4u + (uint32_t)(rd - &resp[4]));
}

/* ---- 主分发 ---- */

void dap_process(const uint8_t *req, uint8_t req_len, uint8_t *resp, uint8_t *resp_len)
{
    uint8_t cmd = req[0];

    *resp_len = 1;
    resp[0] = cmd;

    switch (cmd) {
    case DAP_INFO:
        if (req_len >= 2u) {
            switch (req[1]) {
            case 0x01: resp[1] = 0x01; *resp_len = 2; break;             /* capability: SWD */
            case 0x02: resp[1] = 1;    *resp_len = 2; break;             /* packet count */
            case 0x03: resp[1] = DAP_PACKET_SIZE; resp[2] = 0; *resp_len = 3; break;
            case 0x04: resp[1] = 3; memcpy(&resp[2], "1.0", 3); *resp_len = 5; break;
            case 0x05: resp[1] = 3; memcpy(&resp[2], "WCH", 3); *resp_len = 5; break;
            default:   resp[1] = 0;    *resp_len = 2; break;
            }
        }
        break;

    case DAP_HOST_STATUS:
        break;                                   /* echo only */

    case DAP_CONNECT:
        if (req_len >= 2u && req[1] == 1u) {     /* DAP_PORT_SWD */
            dap_mode = 1;
            resp[1] = 1;
        } else {
            resp[1] = 0;
        }
        *resp_len = 2;
        break;

    case DAP_DISCONNECT:
        dap_mode = 0;
        resp[1] = 0;                             /* 官方 WCH 非标准回 0 (report 08) */
        *resp_len = 2;
        break;

    case DAP_TRANSFER_CONFIGURE:                 /* OpenOCD 连接序列必需 */
        resp[1] = DAP_TRANSFER_OK;
        *resp_len = 2;
        break;

    case DAP_TRANSFER_ABORT:                     /* DESIGN_SPEC §0 TODO-4: no-op */
        *resp_len = 1;
        break;

    case DAP_WRITE_ABORT:
        resp[1] = DAP_TRANSFER_OK;
        *resp_len = 2;
        break;

    case DAP_SWJ_PINS:                           /* DESIGN_SPEC §0 TODO-4: no-op, return pin state */
        resp[1] = 0;
        *resp_len = 2;
        break;

    case DAP_DELAY:                              /* [1..2]=us LE, 纯延时 */
        if (req_len >= 3u) {
            uint16_t us = (uint16_t)(req[1] | ((uint16_t)req[2] << 8));
            uint32_t n = us;
            while (n--) { Delay_Us(1); }
        }
        break;

    case DAP_RESET_TARGET:
        dmi_ndmreset_pulse();
        resp[1] = DAP_TRANSFER_OK;
        *resp_len = 2;
        break;

    case DAP_SWJ_CLOCK:                          /* [1..4]=Hz LE: 记录并映射速度档 */
        if (req_len >= 5u) {
            dap_clock_hz = (uint32_t)req[1] | ((uint32_t)req[2] << 8) |
                           ((uint32_t)req[3] << 16) | ((uint32_t)req[4] << 24);
            if      (dap_clock_hz <= 200000uL)  wire_set_speed(WIRE_SPD_GEAR1);
            else if (dap_clock_hz <= 500000uL)  wire_set_speed(WIRE_SPD_GEAR2);
            else                                 wire_set_speed(WIRE_SPD_GEAR3);
        }
        resp[1] = DAP_TRANSFER_OK;
        *resp_len = 2;
        break;

    case DAP_SWJ_SEQUENCE:                       /* 线级序列 (复位/切换), DMI 桥下无意义 */
        resp[1] = DAP_TRANSFER_OK;
        *resp_len = 2;
        break;

    case DAP_SWD_CONFIGURE:
        resp[1] = DAP_TRANSFER_OK;
        *resp_len = 2;
        break;

    case DAP_TRANSFER:
        handle_transfer(req, req_len, resp, resp_len);
        break;

    case DAP_TRANSFER_BLOCK:
        handle_transfer_block(req, req_len, resp, resp_len);
        break;

    default:
        resp[1] = 0xFF;
        *resp_len = 2;
        break;
    }
}
