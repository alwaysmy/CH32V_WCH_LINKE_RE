/**
 * @file    cmd_parser.c
 * @brief   EP1 vendor command parser — 81/82 protocol
 *
 * Reversed from sub_12CAA:
 *   - buf[0] must be 0x81, response prefix is 0x82
 *   - buf[1] = command group (0x01-0xFF)
 *   - Most groups use buf[3] as sub-command selector
 *   - Response written in-place, sent via EP1 IN
 *
 * Command groups implemented:
 *   0x01: SetWriteMemoryRegion
 *   0x02: Program family (12 sub-commands)
 *   0x03: Read memory region
 *   0x06: Read/Write protection
 *   0x08: Two-wire passthrough
 *   0x0B: Reset family (6 sub-commands)
 *   0x0C: SetSpeed / SetChipType
 *   0x0D: Control family (26 sub-commands)
 *   0x0E: DisableDebug
 *   0x0F: Mode/IAP
 *   0x11: AttachChip
 *   0xFE: Encryption
 *   0xFF: Mode switch
 */

#include "cmd_parser.h"
#include "wire_phy.h"
#include "dmi_frame.h"
#include "dma_phy.h"
#include "ch32v30x_usbhs_device.h"

/* Session state */
uint8_t cmd_buf[CMD_BUF_SIZE];
volatile uint8_t ep1_data_ready = 0;
uint8_t chip_variant = 0;
uint8_t mode_flags = 0;
uint8_t sdi_fwd_enable = 0;
uint8_t link_speed = 0;
uint8_t session_active = 0;

/* ================================================================
 * Helper: send response via EP1 IN
 * ================================================================ */

static void send_response(uint8_t resp_len)
{
    /* Copy response to EP1 TX buffer and trigger send */
    memcpy(&Ep1Buffer[64], cmd_buf, resp_len);
    USBHSD->UEP1_TX_LEN = resp_len;
    USBHSD->UEP1_TX_CTRL = (USBHSD->UEP1_TX_CTRL & ~USBHS_EP_T_RES_MASK)
                            | USBHS_EP_T_RES_ACK;
}

/* Default response: {0x82, group, status=1} */
static void default_response(uint8_t group)
{
    cmd_buf[0] = 0x82;
    cmd_buf[1] = group;
    cmd_buf[2] = 1;         /* success */
}

/* ================================================================
 * Group handlers
 * ================================================================ */

/**
 * Group 0x01: SetWriteMemoryRegion
 * buf[2]=len, buf[3:6]=base_addr(BE), buf[7:10]=length(BE)
 */
static void handle_group_01(uint8_t *buf)
{
    uint32_t base = ((uint32_t)buf[3]<<24)|((uint32_t)buf[4]<<16)|
                    ((uint32_t)buf[5]<<8)|buf[6];
    uint32_t length = ((uint32_t)buf[7]<<24)|((uint32_t)buf[8]<<16)|
                      ((uint32_t)buf[9]<<8)|buf[10];
    (void)base; (void)length;  /* TODO: store for flash programming */
    default_response(0x01);
}

/**
 * Group 0x08: Two-wire passthrough
 * buf[3]=dmi_addr, buf[4:7]=payload(BE), buf[8]=op
 * Constructs sub_5A60 call: payload={buf[4..7]}, a1={buf[3], buf[8]}
 */
static void handle_group_08(uint8_t *buf)
{
    uint32_t payload = ((uint32_t)buf[4]<<24)|((uint32_t)buf[5]<<16)|
                       ((uint32_t)buf[6]<<8)|buf[7];
    uint8_t dmi_addr = buf[3];
    uint8_t op = buf[8];
    int rc;
    uint32_t resp = 0;

    if (mode_flags & 0x01) {
        /* Single-wire mode */
        rc = sdio_xfer(dmi_addr, payload, &resp);
    } else {
        /* Two-wire mode */
        if (op == DMI_OP_READ)
            rc = dmi_read(dmi_addr, &resp);
        else
            rc = dmi_write(dmi_addr, payload);
    }

    /* Build response: echo + result BE */
    cmd_buf[0] = 0x82;
    cmd_buf[1] = 0x08;
    cmd_buf[2] = buf[3];        /* echo dmi addr */
    cmd_buf[3] = (resp >> 24) & 0xFF;
    cmd_buf[4] = (resp >> 16) & 0xFF;
    cmd_buf[5] = (resp >> 8) & 0xFF;
    cmd_buf[6] = resp & 0xFF;
    send_response(7);
}

/**
 * Group 0x0B: Reset family
 * buf[3] = sub-command (01-06)
 */
static void handle_group_0B(uint8_t *buf)
{
    switch (buf[3]) {
    case 0x01:  /* Reset target */
        /* dmcontrol.ndmreset */
        dmi_write(DMI_DMCONTROL, 0x00000003u);  /* ndmreset=1 + dmactive */
        Delay_Ms(10);
        dmi_write(DMI_DMCONTROL, 0x00000001u);  /* release reset */
        break;
    case 0x04:  /* RST pin low (PC8 on original, TODO on our board) */
        /* GPIO toggle RST pin low */
        break;
    case 0x05:  /* Release RST */
        break;
    default:
        break;
    }
    default_response(0x0B);
}

/**
 * Group 0x0C: SetSpeed + implicit chip type
 * buf[3]=chip_id, buf[4]=speed (1/2/3 or 0xFF)
 */
static void handle_group_0C(uint8_t *buf)
{
    chip_variant = buf[3];
    link_speed = buf[4];
    default_response(0x0C);
}

/**
 * Group 0x0D: Control family (26+ sub-commands)
 * buf[3] = sub-command
 */
static void handle_group_0D(uint8_t *buf)
{
    switch (buf[3]) {
    case 0x01:  /* GetDeviceVersion */
        /* Clear session state */
        session_active = 0;
        sdi_fwd_enable = 0;
        mode_flags = 0;
        /* Response: 82 0D 04 02 <ver> <var> 00 */
        cmd_buf[0] = 0x82;
        cmd_buf[1] = 0x0D;
        cmd_buf[2] = 4;
        cmd_buf[3] = 0x02;
        cmd_buf[4] = 38;                /* version 38 = v2.18 */
        cmd_buf[5] = 0x12;              /* variant = LinkE */
        cmd_buf[6] = 0;
        send_response(7);
        return;

    case 0x02:  /* SetChipType / GetLinkedMCUID (attach) */
        chip_variant = buf[3];
        session_active = 1;
        /* Try reading ChipID via DMI */
        {
            uint32_t resp = 0;
            dmi_read(0x11, &resp);      /* read dmstatus as probe */
            cmd_buf[3] = buf[3];       /* echo chip type */
            cmd_buf[4] = (resp >> 24)&0xFF;
            cmd_buf[5] = (resp >> 16)&0xFF;
            cmd_buf[6] = (resp >> 8)&0xFF;
            cmd_buf[7] = resp&0xFF;
            cmd_buf[2] = 1;
            send_response(8);
        }
        return;

    case 0x09:  /* Opt33VOut(1): PA5=0 (low-active) */
        /* On our board PA5=SWCLK! Skip power control. */
        break;
    case 0x0A:  /* Opt33VOut(0): PA5=1 */
        break;

    case 0x13:  /* SetRSTPin(0) */
    case 0x14:  /* SetRSTPin(1) */
    case 0x15:  /* SetRSTPin Hi-Z */
        /* TODO: implement with actual RST pin */
        break;

    case 0xEE:  /* SDI control */
        switch (buf[4]) {
        case 0x00:  /* Enable forwarding */
            sdi_fwd_enable = 1;
            break;
        case 0x01:  /* Disable forwarding */
            sdi_fwd_enable = 0;
            break;
        case 0x02:  /* 1-line mode */
            mode_flags &= ~0x80;
            break;
        case 0x03:  /* 2-line mode */
            mode_flags |= 0x80;
            break;
        }
        break;

    case 0xFC:  /* SetClearFlashPara */
        /* Store flash erase parameter */
        break;

    default:
        break;
    }
    default_response(0x0D);
}

/**
 * Group 0xFE: Encryption
 * buf[2]==8: enable (derive key from buf[3..8])
 * buf[2]==1: disable
 */
static void handle_group_FE(uint8_t *buf)
{
    if (buf[2] == 8) {
        /* Enable encryption: derive key from buf[3..8] */
        /* TODO: store key for data XOR during flash programming */
    } else if (buf[2] == 1) {
        /* Disable encryption */
    }
    cmd_buf[2] = 1;
}

/* ================================================================
 * Main command dispatcher (called from main loop when EP1 data ready)
 * ================================================================ */

void cmd_parser_process(uint8_t *buf, uint8_t len)
{
    uint8_t group;

    if (len < 2) return;
    if (buf[0] != 0x81) return;

    /* Prepare response buffer: prefix 0x82, default len=4 */
    buf[0] = 0x82;
    group = buf[1];

    switch (group) {
    case 0x01:  handle_group_01(buf);     break;
    case 0x02:  default_response(0x02);   break;  /* TODO: Program family */
    case 0x03:  default_response(0x03);   break;  /* TODO: Read memory */
    case 0x06:  default_response(0x06);   break;  /* TODO: Protection */
    case 0x08:  handle_group_08(buf);     break;
    case 0x0B:  handle_group_0B(buf);     break;
    case 0x0C:  handle_group_0C(buf);     break;
    case 0x0D:  handle_group_0D(buf);     break;
    case 0x0E:  default_response(0x0E);   break;  /* TODO: DisableDebug */
    case 0x0F:  default_response(0x0F);   break;  /* TODO: Mode/IAP */
    case 0x11:  handle_group_0D(buf);     break;  /* Attach uses same path */
    case 0xFE:  handle_group_FE(buf);     break;
    case 0xFF:  default_response(0xFF);   break;
    default:    default_response(group);  break;
    }

    send_response(4);
}
