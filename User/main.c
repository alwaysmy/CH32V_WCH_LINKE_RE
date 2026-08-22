/**
 * @file    main.c
 * @brief   WCH-Link compatible debugger firmware
 *          CH32V307VCT6, PA7=SWDIO, PA5=SWCLK
 *
 * Main loop: 4-task scheduler (matching original sub_23E0):
 *   1. EP1 command parser (vendor 81/82 protocol)
 *   2. SDI printf forwarding (data0/data1 polling)
 *   3. CDC data pump (ring buffer -> EP1 IN)
 *   4. DAP handler (TODO)
 */

#include "debug.h"
#include "ch32v30x_usbhs_device.h"
#include "config.h"
#include "wire_phy.h"
#include "dma_phy.h"
#include "dmi_frame.h"
#include "cmd_parser.h"
#include "sdi_printf.h"
#include "dap_handler.h"

/* Extern from usbhs_device.c */
extern u8 EP2_OUT_Flag;
extern u8 EP2_Rx_Cnt;

int main(void)
{
    uint32_t dmstatus;

    /* System init */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    SystemCoreClockUpdate();
    Delay_Init();
    USART_Printf_Init(115200);
    printf("\r\n=== WCH-LinkE RE ===\r\n");

    /* USBHS device init */
    USBHS_RCC_Init();
    USBHS_Device_Init(ENABLE);
    NVIC_EnableIRQ(USBHS_IRQn);
    printf("usbhs: init done\r\n");

    /* Two-wire engine init + activation (idle clocks) */
    wire_init();
    printf("wire: two-wire init\r\n");
    wire_activate();

    /* Single-wire DMA engine init + magic words */
    sdio_init();
    printf("sdio: single-wire DMA init\r\n");
    /* NOTE: sdio_activate() sends magic words via DMA. This is a different
     * protocol from two-wire. Uncomment only when testing single-wire:
     * sdio_activate();
     */

    /* Verify target communication via dmstatus read */
    dmstatus = 0;
    for (int i = 0; i < 12; i++) {
        if (dmi_read(DMI_DMSTATUS, &dmstatus) == WIRE_OK && dmstatus != 0)
            break;
        Delay_Ms(5);
    }
    printf("dmstatus = 0x%08lX\r\n", dmstatus);

    printf("=== Init complete, entering main loop ===\r\n");

    /* Main loop — task scheduler matching original firmware structure */
    while (1) {
        /* Task 1: EP1/EP2 command processing */
        if (EP2_OUT_Flag) {
            EP2_OUT_Flag = 0;
            static uint8_t resp_buf[128];  /* static: large enough for DAP Transfer */
            uint8_t resp_len = 0;

            if (Ep2Buffer[0] == 0x81) {
                /* Vendor command protocol */
                cmd_parser_process(Ep2Buffer, EP2_Rx_Cnt);
            } else if (Ep2Buffer[0] <= 0x1D) {
                /* CMSIS-DAP command */
                dap_process(Ep2Buffer, EP2_Rx_Cnt, resp_buf, &resp_len);
                /* Send response via EP2 IN */
                memcpy(&Ep2Buffer[64], resp_buf, resp_len);
                USBHSD->UEP2_TX_LEN = resp_len;
                USBHSD->UEP2_TX_CTRL = (USBHSD->UEP2_TX_CTRL & ~USBHS_EP_T_RES_MASK)
                                        | USBHS_EP_T_RES_ACK;
            }
        }

        /* Task 2: SDI printf forwarding */
        sdi_printf_poll();

        /* Task 3: CDC data pump — drain ring buffer to EP3 IN */
        if (sdi_ring_count() > 0) {
            uint8_t byte;
            /* Send up to 64 bytes per packet via EP1 IN (CDC data) */
            uint8_t pkt[64];
            int cnt = 0;
            while (cnt < 64 && sdi_ring_get(&byte) == 0) {
                pkt[cnt++] = byte;
            }
            if (cnt > 0) {
                memcpy(&Ep1Buffer[64], pkt, cnt);
                USBHSD->UEP1_TX_LEN = cnt;
                USBHSD->UEP1_TX_CTRL = (USBHSD->UEP1_TX_CTRL & ~USBHS_EP_T_RES_MASK)
                                        | USBHS_EP_T_RES_ACK;
            }
        }

        /* Task 4: DAP handler (TODO - Phase 2) */
    }
}
