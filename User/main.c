/**
 * @file    main.c
 * @brief   WCH-Link compatible debugger firmware - Phase 1 bring-up
 *          CH32V307VCT6, PA7=SWDIO, PA5=SWCLK
 *
 * Phase 1: USBHS enumeration + two-wire engine dmstatus read test
 */

#include "debug.h"
#include "ch32v30x_usbhs_device.h"
#include "config.h"
#include "wire_phy.h"
#include "dmi_frame.h"

/* Forward declaration from ch32v30x_it.c */
void USBHS_IRQHandler(void);

int main(void)
{
    uint32_t dmstatus;

    /* System init */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    SystemCoreClockUpdate();
    Delay_Init();
    SDI_Printf_Enable();
    printf("\r\n=== WCH-LinkE RE Phase 1: USB + two-wire bring-up ===\r\n");

    /* USBHS device init */
    USBHS_RCC_Init();
    USBHS_Device_Init(ENABLE);
    NVIC_EnableIRQ(USBHS_IRQn);
    printf("usbhs: init done, VID=1A86 PID=8012\r\n");

    /* Two-wire engine init */
    wire_init();
    printf("wire: PA7=SWDIO PA5=SWCLK init done\r\n");

    /* Activation sequence */
    wire_activate();
    printf("wire: activation sent\r\n");

    /* Read dmstatus (loop with retry) */
    printf("wire: reading dmstatus...\r\n");
    for (int retry = 0; retry < 12; retry++) {
        dmstatus = dmi_read_dmstatus();
        if (dmstatus != 0) break;
        Delay_Ms(5);
    }
    printf("wire: dmstatus = 0x%08lX\r\n", dmstatus);

    /* Check if target responded */
    if (dmstatus == 0) {
        printf("wire: WARNING - no dmstatus response (target not connected?)\r\n");
    } else {
        /* Halt target test */
        printf("wire: halting target...\r\n");
        if (dmi_halt_target() == WIRE_OK) {
            Delay_Ms(10);
            dmstatus = dmi_read_dmstatus();
            printf("wire: dmstatus after halt = 0x%08lX\r\n", dmstatus);

            /* Resume target */
            dmi_resume_target();
            Delay_Ms(10);
            dmstatus = dmi_read_dmstatus();
            printf("wire: dmstatus after resume = 0x%08lX\r\n", dmstatus);
        } else {
            printf("wire: halt FAILED\r\n");
        }
    }

    printf("=== Phase 1 bring-up complete ===\r\n");

    while (1) {
        /* Main loop placeholder */
    }
}
