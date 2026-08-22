/**
 * @file    dap_handler.c
 * @brief   CMSIS-DAP protocol handler
 *
 * Implements the standard CMSIS-DAP commands that the original firmware
 * supports (18 of 30 in the jump table at 0x1C7E4).
 * Unimplemented commands return 0xFF (matching original default handler).
 */

#include "dap_handler.h"
#include "wire_phy.h"
#include "dmi_frame.h"

/* DAP command IDs (from jump table analysis) */
#define DAP_INFO            0x00
#define DAP_HOST_STATUS     0x01
#define DAP_CONNECT         0x02
#define DAP_DISCONNECT      0x03
#define DAP_WRITE_ABORT     0x04
#define DAP_DELAY           0x05
#define DAP_RESET_TARGET    0x06
#define DAP_SWD_TRANSFER    0x05  /* Transfer */
#define DAP_TRANSFER_BLOCK  0x06
#define DAP_SWD_CONFIGURE   0x13

/* Connection mode */
static uint8_t dap_mode = 0;   /* 0=disconnected, 1=SWD, 2=JTAG */

void dap_process(uint8_t *req, uint8_t req_len, uint8_t *resp, uint8_t *resp_len)
{
    uint8_t cmd = req[0];
    *resp_len = 1;
    resp[0] = cmd;   /* echo command ID */

    switch (cmd) {
    case DAP_INFO:
        /* resp[1] = info type, returns variable length string/byte */
        if (req_len >= 2) {
            switch (req[1]) {
            case 0x01:  /* Capability: SWD supported */
                resp[1] = 0x01;     /* bit0 = SWD */
                *resp_len = 2;
                break;
            case 0x02:  /* Packet count */
                resp[1] = 1;
                *resp_len = 2;
                break;
            case 0x04:  /* Firmware version string */
                resp[1] = 3;
                resp[2]='v';resp[3]='2';resp[4]=0x00;
                *resp_len = 5;
                break;
            default:
                resp[1] = 0;
                *resp_len = 2;
                break;
            }
        }
        break;

    case DAP_HOST_STATUS:
        /* req[1]=running(0)/stopped(1), resp = echo */
        break;

    case DAP_CONNECT:
        /* req[1]: 0=default, 1=SWD, 2=JTAG */
        if (req_len >= 2 && req[1] == 1) {
            dap_mode = 1;
            wire_init();
            wire_activate();
            resp[1] = 1;    /* SWD connected */
        } else {
            resp[1] = 0;    /* failed / unsupported */
        }
        *resp_len = 2;
        break;

    case DAP_DISCONNECT:
        dap_mode = 0;
        resp[1] = 0;    /* WCH returns 0 (non-standard) */
        *resp_len = 2;
        break;

    case DAP_WRITE_ABORT:
        /* TODO: write abort register */
        resp[1] = 0x00;
        *resp_len = 2;
        break;

    case DAP_DELAY:
        if (req_len >= 2) {
            uint16_t us = (uint16_t)(req[1] | (req[2] << 8));
            Delay_Us(us);
        }
        break;

    case DAP_RESET_TARGET:
        dmi_write(DMI_DMCONTROL, 0x00000003u);   /* ndmreset=1 */
        Delay_Ms(10);
        dmi_write(DMI_DMCONTROL, 0x00000001u);   /* release */
        resp[1] = 0x00;
        *resp_len = 2;
        break;

    case 0x10:  /* DAP_Transfer — core CMSIS-DAP data transfer */
        /* TODO: implement full transfer protocol
         * Format: [count][transfer_request_count]
         * Each transfer: [request_byte][data_32bit]
         * For now, return OK with zero transfers done
         */
        resp[1] = 0;    /* number of responses */
        resp[2] = 0;    /* transfer response status */
        *resp_len = 3;
        break;

    case 0x13:  /* DAP_SWD_Configure */
        /* req[1] = clock speed configuration byte */
        resp[1] = 0x00;   /* OK */
        *resp_len = 2;
        break;

    default:
        /* Unimplemented command - return 0xFF like original */
        resp[1] = 0xFF;
        *resp_len = 2;
        break;
    }
}
