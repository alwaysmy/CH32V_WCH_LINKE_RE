/********************************** (C) COPYRIGHT *******************************
* File Name          : main.c
* Description        : WCH-Link-compatible debugger firmware (CH32V307VCT6)
*                      Base: cleaned from WCH IAP example (IAP/flash code removed)
*                      Protocol refs: kimi_workspace\交叉验证报告.md,
*                                    fw_wire\线协议规格书.md, fw_wire_1w\单线协议规格书.md
*
* Phase plan:
*   1. USBHS device (PB6/PB7, FS mode): bulk OUT/IN command channel (81/82)  <- THIS
*      + optional CDC port for SDI forwarding
*   2. Two-wire engine: PA3(SWCLK) + PB1(SWDIO) bit-bang, read dmstatus
*   3. Command layer: 0x08 DMI passthrough first, then 0x0b/0x0d groups
*   4. Download flow (ramcode) + SDI forwarding (data0/1 poll -> CDC)
*   5. Host-side integration (WchMcuDebuggerCli)
*********************************************************************************/

#include "debug.h"
#include "ch32v30x_usbhs_device.h"
#include "wire.h"

int main(void)
{
    uint32_t v = 0;
    int rc;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    SystemCoreClockUpdate();
    Delay_Init();
    SDI_Printf_Enable();
    printf("\r\n== CH32V_WCH_LINKE_RE phase2 bring-up ==\r\n");

    /* Phase 1: USBHS bulk command channel */
    USBHS_RCC_Init();
    USBHS_Device_Init(ENABLE);
    NVIC_EnableIRQ(USBHS_IRQn);
    printf("usbhs: init done\r\n");

    /* Phase 2: two-wire engine bring-up */
    wire_gpio_init();
    printf("wire: gpio init (PB1=SDIO, PA3=SCLK)\r\n");

    {
        int r1, r0, i_s, i_c;
        wire_pin_selftest(&r1, &r0, &i_s, &i_c);
        printf("pin selftest: drive1=%d drive0=%d idle_sdio=%d idle_sclk=%d\r\n", r1, r0, i_s, i_c);
    }

    wire_activate();
    printf("wire: activate sent (magic words + 100 idle clocks)\r\n");

    /* loopback via DM data0 (0x04): write known values, read back */
    {
        uint32_t pats[4] = { 0x12345678u, 0x00000001u, 0x80000000u, 0x00000000u };
        for (int k = 0; k < 4; k++) {
            int a1;
            uint32_t w = pats[k];
            rc = dmi_xfer_dbg(0x04, 2, &w, &a1);
            printf("data0 wr 0x%08lx: aACK=%d dACK=%d\r\n", pats[k], a1, rc);
            v = 0;
            rc = dmi_xfer_dbg(0x04, 1, &v, &a1);
            printf("data0 rd        : aACK=%d dACK=%d value=0x%08lx\r\n", a1, rc, v);
            Delay_Ms(2);
        }
    }
    for (int i = 0; i < 6; i++) {
        int a1;
        v = 0;
        rc = dmi_xfer_dbg(0x11, 1, &v, &a1);
        printf("dmstatus rd%d: aACK=%d dACK=%d value=0x%08lx\r\n", i, a1, rc, v);
        Delay_Ms(2);
    }

    for (int i = 0; i < 12; i++) {
        int a1;
        v = 0;
        rc = dmi_xfer_dbg(0x11, 1, &v, &a1);          /* dmstatus */
        printf("rd try%2d: aACK=%d dACK=%d value=0x%08lx\r\n", i, a1, rc, v);
        Delay_Ms(5);
    }

    for (int i = 0; i < 6; i++) {
        uint32_t d = 0x80000001u;                     /* dmcontrol haltreq+dmactive */
        int a1;
        rc = dmi_xfer_dbg(0x10, 2, &d, &a1);
        printf("wr try%2d: aACK=%d dACK=%d\r\n", i, a1, rc);
        Delay_Ms(5);
    }
    for (int i = 0; i < 6; i++) {
        int a1;
        v = 0;
        rc = dmi_xfer_dbg(0x11, 1, &v, &a1);
        printf("rd2 try%2d: aACK=%d dACK=%d value=0x%08lx\r\n", i, a1, rc, v);
        Delay_Ms(5);
    }

    while(1)
    {
    }
}
