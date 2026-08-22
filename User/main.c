/**
 * @file    main.c
 * @brief   WCH-Link compatible debugger firmware - Phase 1
 *          CH32V307VCT6, PA7=SWDIO, PA5=SWCLK
 *
 * Phase 1: USBHS enumeration + two-wire engine dmstatus read test.
 * Main loop polls USB flags (placeholder for full 5-task scheduler).
 */

#include "debug.h"
#include "ch32v30x_usbhs_device.h"
#include "config.h"
#include "wire_phy.h"
#include "dmi_frame.h"

/* Extern from usbhs_device.h */
/* EP2_OUT_Flag, EP2_Rx_Cnt already declared in ch32v30x_usbhs_device.h */

int main(void)
{
    uint32_t dmstatus;

    /* System init */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    SystemCoreClockUpdate();
    Delay_Init();
    USART_Printf_Init(115200);
    printf("\r\n=== WCH-LinkE RE Phase 1 ===\r\n");

    /* USBHS device init */
    USBHS_RCC_Init();
    USBHS_Device_Init(ENABLE);
    NVIC_EnableIRQ(USBHS_IRQn);
    printf("usbhs: init done\r\n");

    /* Two-wire engine init + activation (idle clocks only) */
    wire_init();
    printf("wire: PA7=SWDIO PA5=SWCLK init\r\n");

    wire_activate();
    printf("wire: activation sent (100 idle clocks)\r\n");

    /* Read dmstatus with retry */
    printf("wire: reading dmstatus...\r\n");
    dmstatus = 0;
    for (int retry = 0; retry < 12; retry++) {
        if (dmi_read(DMI_DMSTATUS, &dmstatus) == WIRE_OK && dmstatus != 0)
            break;
        Delay_Ms(5);
    }
    printf("wire: dmstatus = 0x%08lX\r\n", dmstatus);

    if (dmstatus == 0) {
        printf("wire: no response (target not connected or needs single-wire)\r\n");
    } else {
        /* Halt / resume test */
        printf("wire: halting...\r\n");
        if (dmi_write(DMI_DMCONTROL, 0x80000001u) == WIRE_OK) {
            Delay_Ms(10);
            dmi_read(DMI_DMSTATUS, &dmstatus);
            printf("wire: after halt = 0x%08lX\r\n", dmstatus);

            dmi_write(DMI_DMCONTROL, 0x40000001u);
            Delay_Ms(10);
            dmi_read(DMI_DMSTATUS, &dmstatus);
            printf("wire: after resume = 0x%08lX\r\n", dmstatus);
        } else {
            printf("wire: halt write failed\r\n");
        }
    }

    printf("=== Phase 1 init complete, entering main loop ===\r\n");

    /* Main loop — minimal task scheduler placeholder */
    while (1) {
        /* Task 1: Handle EP2 OUT data (CMSIS-DAP / vendor commands) */
        if (EP2_OUT_Flag) {
            EP2_OUT_Flag = 0;
            /* TODO: dispatch to DAP handler or EP1 command parser */
        }

        /* Task 2: SDI printf forwarding (TODO) */
        /* Task 3: CDC data pump (TODO) */
    }
}
