/**
 * @file    main.c
 * @brief   WCH-Link 兼容调试器固件 — CH32V307VCT6, USBHS(HS PHY, FS 模式)
 *
 * 主循环 4 任务 (对应官方 sub_23E0 结构):
 *   1. EP2 命令分发: 0x81 → EP1 vendor 协议, 否则 → CMSIS-DAP
 *   2. SDI printf 转发轮询 (data0/data1)
 *   3. CDC 数据泵: 环形缓冲 → EP1 IN (检查上一包已取走)
 *   4. (Phase 2) 下载流水线
 *
 * 端点: EP2 OUT=命令入口 (WinUSB IF0), EP1 IN=vendor 应答 + CDC 数据,
 *      EP3=CDC, EP4=CDC 通知。上电不自跑 attach — 由 0x0D-02/0x11 命令触发
 *      (官方行为; 避免无目标时阻塞启动)。
 */

#include <string.h>
#include "debug.h"
#include "ch32v30x_usbhs_device.h"
#include "config.h"
#include "wire_phy.h"
#include "dma_phy.h"
#include "dmi_frame.h"
#include "cmd_parser.h"
#include "sdi_printf.h"
#include "dap_handler.h"

extern u8 EP1_OUT_Flag;                 /* USBHS ISR 置位 (vendor 通道 EP1 OUT) */
extern u8 EP1_Rx_Cnt;
extern u8 EP2_OUT_Flag;                 /* USBHS ISR 置位 (usbhs_device.c:410) */
extern u8 EP2_Rx_Cnt;


int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    SystemCoreClockUpdate();
    Delay_Init();
    USART_Printf_Init(115200);
    printf("\r\n=== WCH-LinkE RE (merged 2026-09-06) clk=%lu ===\r\n",
           (unsigned long)SystemCoreClock);

    /* USBHS: HS PHY + FS 模式 (官方同款, CONTROL=DMA|BUSY|FULL_SPEED) */
    USBHS_RCC_Init();
    USBHS_Device_Init(ENABLE);
    NVIC_EnableIRQ(USBHS_IRQn);
    printf("usbhs: init done\r\n");

    wire_init();
    board_rst_init();
    sdio_init();
    printf("wire/sdio: init done (idle, no attach)\r\n");

    while (1) {
        /* ---- 任务 1a: EP1 OUT vendor 通道 (官方原生配置 cfg2: DLL/minichlink 走这里) ---- */
        if (EP1_OUT_Flag) {
            EP1_OUT_Flag = 0;
            if (Ep1Buffer[0] == 0x81u) {
                g_vendor_resp_ep = 1;                        /* 应答 EP1 IN */
                cmd_parser_process(Ep1Buffer, EP1_Rx_Cnt);
            }
            /* ISR 处理 EP1 OUT 后置 NAK, 处理完必须重新挂载 */
            USBHSD->UEP1_RX_CTRL = (USBHSD->UEP1_RX_CTRL & ~USBHS_EP_R_RES_MASK)
                                    | USBHS_EP_R_RES_ACK;
        }

        /* ---- 任务 1b: EP2 命令分发 (复合配置 cfg1: WinUSB 接口) ---- */
        if (EP2_OUT_Flag) {
            static uint8_t resp_buf[64];         /* DAP 应答, 不大于包尺寸 */
            uint8_t resp_len = 0;

            EP2_OUT_Flag = 0;

            if (USBHS_Dev_Config == 2u) {
                /* 原生配置下 EP2 OUT = 下载 bulk 数据流 (Phase 2: ramcode 通道), 暂丢弃 */
            } else if (Ep2Buffer[0] == 0x81u) {
                /* 复合配置: vendor 包走 EP2 OUT (WinUSB IF0), 应答 EP3 IN */
                g_vendor_resp_ep = 3;
                cmd_parser_process(Ep2Buffer, EP2_Rx_Cnt);
            } else if (Ep2Buffer[0] <= 0x1Du) {
                dap_process(Ep2Buffer, EP2_Rx_Cnt, resp_buf, &resp_len);
                if (resp_len > 64u) resp_len = 64u;
                /* DAP 应答走 EP3 IN (官方 cfg1: IF0 = EP2 OUT + EP3 IN) */
                if ((USBHSD->UEP3_TX_CTRL & USBHS_EP_T_RES_MASK) != USBHS_EP_T_RES_ACK) {
                    memcpy(&Ep3Buffer[64], resp_buf, resp_len);
                    USBHSD->UEP3_TX_LEN = resp_len;
                    USBHSD->UEP3_TX_CTRL = (USBHSD->UEP3_TX_CTRL & ~USBHS_EP_T_RES_MASK)
                                            | USBHS_EP_T_RES_ACK;
                }
            }
        }

        /* ---- 任务 2: SDI printf 转发 ---- */
        sdi_printf_poll();

        /* ---- 任务 3: CDC 泵 (环 → EP1 IN, 非阻塞) ----
         * 官方 CDC 输出为 EP1 IN 纯透传; 固件不查主机连接。 */
        while (sdi_ring_count() > 0u) {
            uint8_t pkt[64];
            int cnt = 0;
            if ((USBHSD->UEP1_TX_CTRL & USBHS_EP_T_RES_MASK) == USBHS_EP_T_RES_ACK)
                break;                           /* 上一包未被取走 */
            while (cnt < 64 && sdi_ring_get(&pkt[cnt]) == 0) cnt++;
            if (cnt == 0) break;
            memcpy(&Ep1Buffer[64], pkt, (uint32_t)cnt);
            USBHSD->UEP1_TX_LEN = (uint8_t)cnt;
            USBHSD->UEP1_TX_CTRL = (USBHSD->UEP1_TX_CTRL & ~USBHS_EP_T_RES_MASK)
                                    | USBHS_EP_T_RES_ACK;
        }
    }
}
