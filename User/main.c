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
#include "usb_transport.h"
#include "config.h"
#include "wire_phy.h"
#include "dma_phy.h"
#include "dmi_frame.h"
#include "cmd_parser.h"
#include "sdi_printf.h"
#include "dap_handler.h"
#include "flash_prog.h"

int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    SystemCoreClockUpdate();
    Delay_Init();
    USART_Printf_Init(115200);
    printf("\r\n=== WCH-LinkE RE (Phase 2) clk=%lu ===\r\n",
           (unsigned long)SystemCoreClock);

    /* USBHS 480M HS / FS 传输层初始化 (与协议层解耦) */
    usb_transport_init();
    printf("usbhs: init done\r\n");

    sdio_init();
    wire_init();
    board_rst_init();
    flash_prog_reset();
    printf("wire/sdio/flash_prog: init done (idle, no attach)\r\n");

    while (1) {
        usb_rx_events_t ev;

        usb_transport_poll_events(&ev);

        if (ev.bus_reset) {
            flash_prog_reset();
            sdi_printf_set_enable(0u);
            g_sess.sdi_fwd = 0u;
        }

        /* ---- 任务 1a: EP1 OUT vendor 通道 (官方原生配置 index0: DLL/minichlink 走这里) ---- */
        if (ev.ep1_ready) {
            uint8_t *ep1_buf = usb_transport_ep_rx_buf(1u);
            if (ev.ep1_len > 0u && ep1_buf[0] == 0x81u) {
                g_vendor_resp_ep = 1u;                       /* 应答 EP1 IN */
                cmd_parser_process(ep1_buf, (uint8_t)(ev.ep1_len > 64u ? 64u : ev.ep1_len));
            }
            usb_transport_ep_rx_rearm(1u);
        }

        /* ---- 任务 1b: EP2 OUT (Phase 2 烧录数据流 / 复合配置 WinUSB+DAP) ---- */
        if (ev.ep2_ready) {
            uint8_t *ep2_buf = usb_transport_ep_rx_buf(2u);
            if (flash_prog_ep2_accepts_packet(ep2_buf, ev.ep2_len)) {
                /* 0x02-05 (ramcode) 或 0x02-02/03/04 (写 Flash 数据流) */
                flash_prog_on_ep2_out(ep2_buf, ev.ep2_len);
            } else if (ev.ep2_len > 0u && ep2_buf[0] == 0x81u) {
                /* IF0 EP2 OUT 收到 vendor 命令: 应答同接口 EP2 IN (避免污染 IF2 CDC EP3 IN) */
                g_vendor_resp_ep = 2u;
                cmd_parser_process(ep2_buf, (uint8_t)(ev.ep2_len > 64u ? 64u : ev.ep2_len));
            } else if (ev.ep2_len > 0u && ep2_buf[0] <= 0x1Du) {
                static uint8_t resp_buf[64];
                uint8_t resp_len = 0;
                tim_timeout_t to;

                dap_process(ep2_buf, (uint8_t)(ev.ep2_len > 64u ? 64u : ev.ep2_len), resp_buf, &resp_len);
                if (resp_len > 64u) resp_len = 64u;
                /* IF0 DAP 应答走同接口 EP2 IN (不与 IF2 CDC EP3 IN 冲突) */
                tim_timeout_start_ms(&to, 50u);
                while (!usb_transport_ep_tx_ready(2u)) {
                    if (tim_timeout_expired(&to)) break;
                }
                if (usb_transport_ep_tx_ready(2u)) {
                    usb_transport_ep_send(2u, resp_buf, resp_len);
                }
            }
            usb_transport_ep_rx_rearm(2u);
        }

        /* ---- 任务 2: Phase 2 烧录/读内存泵轮询 (EP2 IN 非阻塞) ---- */
        flash_prog_poll();

        /* ---- 任务 3: SDI printf 转发 (Flash 流水线空闲时才轮询, 防止与 DMI 流式读冲突) ---- */
        if (!flash_prog_is_busy()) {
            sdi_printf_poll();
        }

        /* ---- 任务 4: CDC 泵 (SDI 环 → EP3 IN, 非阻塞) ----
         * RV 配置下 IF2 CDC-Data 使用 EP3 IN (0x83); 避免与 IF0 EP1 IN 命令应答冲突。 */
        while (sdi_ring_count() > 0u) {
            uint8_t pkt[64];
            int cnt = 0;
            if (!usb_transport_ep_tx_ready(3u))
                break;                           /* 上一包未被取走 */
            while (cnt < 64 && sdi_ring_get(&pkt[cnt]) == 0) cnt++;
            if (cnt == 0) break;
            usb_transport_ep_send(3u, pkt, (uint16_t)cnt);
        }
    }
}
