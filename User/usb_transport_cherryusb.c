/**
 * @file    usb_transport_cherryusb.c
 * @brief   CherryUSB USBHS (480 Mbps HS + FS fallback) transport adapter
 *          with MS OS 2.0 WinUSB + RV-DAP naming + CDC-ACM
 */

#include "usb_transport.h"
#include "ch32v30x.h"
#include "debug.h"
#include "config.h"
#include "usbd_core.h"
#include "usbd_cdc_acm.h"
#include <string.h>

#define USBD_BUS_ID         0u
#define USBD_VID            0x1A86u
#define USBD_PID_RV_FS      0x8010u  /* Official WCH-LinkRV (Full-Speed MPS=64, WCHLinkW64.SYS) */
#define USBD_PID_DAP_HS     0x8012u  /* High-Speed 480Mbps MPS=512, MS OS 2.0 WinUSB + RV-DAP */
#define USBD_BCD_DEVICE     0x0224u

#define USB_MODE_MAGIC_RV_FS   0xA510u
#define USB_MODE_MAGIC_DAP_HS  0xA512u

#define EP1_OUT_ADDR        0x01u
#define EP1_IN_ADDR         0x81u
#define EP2_OUT_ADDR        0x02u
#define EP2_IN_ADDR         0x82u
#define EP3_OUT_ADDR        0x03u
#define EP3_IN_ADDR         0x83u
#define EP4_IN_ADDR         0x84u

#define MS_OS_20_VENDOR_CODE 0x02u

static uint8_t s_usb_mode = USB_MODE_RV_FS;

/* ---- Mode 0: Official WCH-LinkRV FS Device Descriptor (USB 2.00, PID=0x8010) ---- */
static const uint8_t s_dev_desc_rv[18] = {
    0x12, 0x01,
    0x00, 0x02,                                     /* bcdUSB = 2.00 (no BOS/MSOS20) */
    0xEF, 0x02, 0x01, 0x40,                         /* IAD composite, EP0 MPS=64 */
    (uint8_t)(USBD_VID & 0xFFu), (uint8_t)(USBD_VID >> 8),
    (uint8_t)(USBD_PID_RV_FS & 0xFFu), (uint8_t)(USBD_PID_RV_FS >> 8),
    (uint8_t)(USBD_BCD_DEVICE & 0xFFu), (uint8_t)(USBD_BCD_DEVICE >> 8),
    0x01, 0x02, 0x03, 0x01
};

/* ---- Mode 1: High-Speed WinUSB RV-DAP Device Descriptor (USB 2.01, PID=0x8012) ---- */
static const uint8_t s_dev_desc_dap[18] = {
    0x12, 0x01,
    0x01, 0x02,                                     /* bcdUSB = 2.01 (enables BOS/MSOS20) */
    0xEF, 0x02, 0x01, 0x40,                         /* IAD composite, EP0 MPS=64 */
    (uint8_t)(USBD_VID & 0xFFu), (uint8_t)(USBD_VID >> 8),
    (uint8_t)(USBD_PID_DAP_HS & 0xFFu), (uint8_t)(USBD_PID_DAP_HS >> 8),
    (uint8_t)(USBD_BCD_DEVICE & 0xFFu), (uint8_t)(USBD_BCD_DEVICE >> 8),
    0x01, 0x02, 0x03, 0x01
};

/* ---- High-Speed Config Descriptor (120B, Bulk MPS=512B) ----
 * IF0: FF/80/55 RV-DAP vendor 4 endpoints (EP2 IN/OUT, EP1 IN/OUT)
 * IF1: CDC-Comm (EP4 IN)
 * IF2: CDC-Data (EP3 IN/OUT) */
static const uint8_t s_cfg_desc_hs[120] = {
    0x09, 0x02, 0x78, 0x00, 0x03, 0x01, 0x00, 0x80, 0x32,
    /* IAD IF0: RV-DAP */
    0x08, 0x0B, 0x00, 0x01, 0xFF, 0x00, 0x00, 0x04,
    /* IF0: FF/80/55, 4 bulk endpoints */
    0x09, 0x04, 0x00, 0x00, 0x04, 0xFF, 0x80, 0x55, 0x04,
    0x07, 0x05, EP2_IN_ADDR,  0x02, 0x00, 0x02, 0x00,
    0x07, 0x05, EP2_OUT_ADDR, 0x02, 0x00, 0x02, 0x00,
    0x07, 0x05, EP1_IN_ADDR,  0x02, 0x00, 0x02, 0x00,
    0x07, 0x05, EP1_OUT_ADDR, 0x02, 0x00, 0x02, 0x00,
    /* IAD IF1+IF2: CDC-ACM */
    0x08, 0x0B, 0x01, 0x02, 0x02, 0x02, 0x01, 0x05,
    /* IF1: CDC Comm */
    0x09, 0x04, 0x01, 0x00, 0x01, 0x02, 0x02, 0x01, 0x00,
    0x05, 0x24, 0x00, 0x10, 0x01,
    0x05, 0x24, 0x01, 0x00, 0x02,
    0x04, 0x24, 0x02, 0x02,
    0x05, 0x24, 0x06, 0x01, 0x02,
    0x07, 0x05, EP4_IN_ADDR,  0x03, 0x40, 0x00, 0x04,
    /* IF2: CDC Data */
    0x09, 0x04, 0x02, 0x00, 0x02, 0x0A, 0x00, 0x00, 0x00,
    0x07, 0x05, EP3_IN_ADDR,  0x02, 0x00, 0x02, 0x00,
    0x07, 0x05, EP3_OUT_ADDR, 0x02, 0x00, 0x02, 0x00,
};

/* ---- Full-Speed Config Descriptor (120B, Bulk MPS=64B) ---- */
static const uint8_t s_cfg_desc_fs[120] = {
    0x09, 0x02, 0x78, 0x00, 0x03, 0x01, 0x00, 0x80, 0x32,
    0x08, 0x0B, 0x00, 0x01, 0xFF, 0x00, 0x00, 0x04,
    0x09, 0x04, 0x00, 0x00, 0x04, 0xFF, 0x80, 0x55, 0x04,
    0x07, 0x05, EP2_IN_ADDR,  0x02, 0x40, 0x00, 0x00,
    0x07, 0x05, EP2_OUT_ADDR, 0x02, 0x40, 0x00, 0x00,
    0x07, 0x05, EP1_IN_ADDR,  0x02, 0x40, 0x00, 0x00,
    0x07, 0x05, EP1_OUT_ADDR, 0x02, 0x40, 0x00, 0x00,
    0x08, 0x0B, 0x01, 0x02, 0x02, 0x02, 0x01, 0x05,
    0x09, 0x04, 0x01, 0x00, 0x01, 0x02, 0x02, 0x01, 0x00,
    0x05, 0x24, 0x00, 0x10, 0x01,
    0x05, 0x24, 0x01, 0x00, 0x02,
    0x04, 0x24, 0x02, 0x02,
    0x05, 0x24, 0x06, 0x01, 0x02,
    0x07, 0x05, EP4_IN_ADDR,  0x03, 0x40, 0x00, 0x01,
    0x09, 0x04, 0x02, 0x00, 0x02, 0x0A, 0x00, 0x00, 0x00,
    0x07, 0x05, EP3_IN_ADDR,  0x02, 0x40, 0x00, 0x00,
    0x07, 0x05, EP3_OUT_ADDR, 0x02, 0x40, 0x00, 0x00,
};

static uint8_t s_other_speed_desc[120];

static const uint8_t s_dev_qual_desc[10] = {
    0x0A, 0x06, 0x01, 0x02, 0xEF, 0x02, 0x01, 0x40, 0x01, 0x00
};

static const char *s_string_descs_rv[] = {
    (const char[]){ 0x09, 0x04 }, /* 0: LangID en-US */
    "wch.cn",                     /* 1: Manufacturer */
    "WCH-LinkRV",                 /* 2: Product (official RV name) */
    "0001A0000002",               /* 3: Serial */
    "WCH-LinkRV",                 /* 4: IF0 WCH-LinkRV */
    "WCH-LinkE CDC",              /* 5: IF1/IF2 CDC */
};

static const char *s_string_descs_dap[] = {
    (const char[]){ 0x09, 0x04 }, /* 0: LangID en-US */
    "wch.cn",                     /* 1: Manufacturer */
    "WCH-LinkE RV-DAP",           /* 2: Product (HS WinUSB RV-DAP) */
    "0001A0000002",               /* 3: Serial */
    "WCH-LinkE RV-DAP",           /* 4: IF0 RV-DAP */
    "WCH-LinkE CDC",              /* 5: IF1/IF2 CDC */
};

/* ---- BOS + MS OS 2.0 Descriptor Set (170B, binds IF0 to WINUSB) ---- */
static const uint8_t s_bos_desc[33] = {
    0x05, 0x0F, 0x21, 0x00, 0x01,
    0x1C, 0x10, 0x05, 0x00,
    0xDF, 0x60, 0xDD, 0xD8, 0x89, 0x45, 0xC7, 0x4C,
    0x9C, 0xD2, 0x65, 0x9D, 0x9E, 0x64, 0x8A, 0x9F,
    0x00, 0x00, 0x03, 0x06,
    0xAA, 0x00,
    MS_OS_20_VENDOR_CODE,
    0x00
};

static const uint8_t s_msos20_desc[170] = {
    /* Descriptor Set Header (10B) */
    0x0A, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x03, 0x06,
    0xAA, 0x00,
    /* Function Subset Header (8B, bFirstInterface=0, wSubsetLength=160) */
    0x08, 0x00, 0x02, 0x00,
    0x00, 0x00, 0xA0, 0x00,
    /* Compatible ID Descriptor (20B, "WINUSB") */
    0x14, 0x00, 0x03, 0x00,
    'W', 'I', 'N', 'U', 'S', 'B', 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    /* Registry Property Descriptor (132B, REG_MULTI_SZ DeviceInterfaceGUIDs) */
    0x84, 0x00, 0x04, 0x00,
    0x07, 0x00, 0x2A, 0x00,
    'D', 0x00, 'e', 0x00, 'v', 0x00, 'i', 0x00, 'c', 0x00, 'e', 0x00,
    'I', 0x00, 'n', 0x00, 't', 0x00, 'e', 0x00, 'r', 0x00, 'f', 0x00,
    'a', 0x00, 'c', 0x00, 'e', 0x00, 'G', 0x00, 'U', 0x00, 'I', 0x00,
    'D', 0x00, 's', 0x00, 0x00, 0x00,
    0x50, 0x00,
    '{', 0x00, 'C', 0x00, 'D', 0x00, 'B', 0x00, '3', 0x00, 'B', 0x00,
    '5', 0x00, 'A', 0x00, 'D', 0x00, '-', 0x00, '2', 0x00, '9', 0x00,
    '3', 0x00, 'B', 0x00, '-', 0x00, '4', 0x00, '6', 0x00, '6', 0x00,
    '3', 0x00, '-', 0x00, 'A', 0x00, 'A', 0x00, '3', 0x00, '6', 0x00,
    '-', 0x00, '1', 0x00, 'A', 0x00, 'A', 0x00, 'E', 0x00, '4', 0x00,
    '6', 0x00, '4', 0x00, '6', 0x00, '3', 0x00, '7', 0x00, '7', 0x00,
    '6', 0x00, '}', 0x00, 0x00, 0x00, 0x00, 0x00
};

static const struct usb_msosv2_descriptor s_msosv2 = {
    .vendor_code = MS_OS_20_VENDOR_CODE,
    .compat_id = s_msos20_desc,
    .compat_id_len = sizeof(s_msos20_desc),
};

static const struct usb_bos_descriptor s_bos = {
    .string = s_bos_desc,
    .string_len = sizeof(s_bos_desc),
};

static const uint8_t *device_descriptor_rv_cb(uint8_t speed)
{
    (void)speed;
    return s_dev_desc_rv;
}

static const uint8_t *device_descriptor_dap_cb(uint8_t speed)
{
    (void)speed;
    return s_dev_desc_dap;
}

static const uint8_t *config_descriptor_fs_cb(uint8_t speed)
{
    (void)speed;
    return s_cfg_desc_fs;
}

static const uint8_t *config_descriptor_dap_cb(uint8_t speed)
{
    return (speed == USB_SPEED_HIGH) ? s_cfg_desc_hs : s_cfg_desc_fs;
}

static const uint8_t *other_speed_descriptor_cb(uint8_t speed)
{
    const uint8_t *src = (speed == USB_SPEED_HIGH) ? s_cfg_desc_fs : s_cfg_desc_hs;
    memcpy(s_other_speed_desc, src, sizeof(s_other_speed_desc));
    s_other_speed_desc[1] = USB_DESCRIPTOR_TYPE_OTHER_SPEED;
    return s_other_speed_desc;
}

static const uint8_t *device_quality_descriptor_cb(uint8_t speed)
{
    (void)speed;
    return s_dev_qual_desc;
}

static const char *string_descriptor_rv_cb(uint8_t speed, uint8_t index)
{
    (void)speed;
    if (index >= (sizeof(s_string_descs_rv) / sizeof(s_string_descs_rv[0]))) {
        return NULL;
    }
    return s_string_descs_rv[index];
}

static const char *string_descriptor_dap_cb(uint8_t speed, uint8_t index)
{
    (void)speed;
    if (index >= (sizeof(s_string_descs_dap) / sizeof(s_string_descs_dap[0]))) {
        return NULL;
    }
    return s_string_descs_dap[index];
}

static const struct usb_descriptor s_usb_desc_rv = {
    .device_descriptor_callback = device_descriptor_rv_cb,
    .config_descriptor_callback = config_descriptor_fs_cb,
    .device_quality_descriptor_callback = NULL,
    .other_speed_descriptor_callback = NULL,
    .string_descriptor_callback = string_descriptor_rv_cb,
    .msosv2_descriptor = NULL,
    .bos_descriptor = NULL,
};

static const struct usb_descriptor s_usb_desc_dap = {
    .device_descriptor_callback = device_descriptor_dap_cb,
    .config_descriptor_callback = config_descriptor_dap_cb,
#ifdef USB_FORCE_FS
    .device_quality_descriptor_callback = NULL,
    .other_speed_descriptor_callback = NULL,
#else
    .device_quality_descriptor_callback = device_quality_descriptor_cb,
    .other_speed_descriptor_callback = other_speed_descriptor_cb,
#endif
    .string_descriptor_callback = string_descriptor_dap_cb,
    .msosv2_descriptor = &s_msosv2,
    .bos_descriptor = &s_bos,
};

/* ---- 4-byte aligned DMA buffers (matching WCH drv footprint: 3072 B) ---- */
static __attribute__((aligned(4))) uint8_t s_ep1_rx_buf[512];
static __attribute__((aligned(4))) uint8_t s_ep1_tx_buf[512];
static __attribute__((aligned(4))) uint8_t s_ep2_rx_buf[512];
static __attribute__((aligned(4))) uint8_t s_ep2_tx_buf[512];
static __attribute__((aligned(4))) uint8_t s_ep3_rx_buf[512];
static __attribute__((aligned(4))) uint8_t s_ep3_tx_buf[512];

/* ---- Transport state ---- */
static volatile uint8_t  s_configured = 0u;
static volatile uint8_t  s_bus_reset  = 0u;
static volatile uint8_t  s_ep1_ready  = 0u;
static volatile uint16_t s_ep1_len    = 0u;
static volatile uint8_t  s_ep2_ready  = 0u;
static volatile uint16_t s_ep2_len    = 0u;
static volatile uint8_t  s_tx_busy[5];
static volatile uint32_t s_irq_lock_depth = 0u;

static struct usbd_interface s_intf_rv;
static struct usbd_interface s_intf_cdc_comm;
static struct usbd_interface s_intf_cdc_data;

static uint16_t active_mps(void)
{
    return (usbd_get_port_speed(USBD_BUS_ID) == USB_SPEED_HIGH) ? 512u : 64u;
}

static void ep1_out_cb(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)busid; (void)ep;
    s_ep1_len   = (uint16_t)(nbytes > 512u ? 512u : nbytes);
    s_ep1_ready = 1u;
}

static void ep2_out_cb(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)busid; (void)ep;
    s_ep2_len   = (uint16_t)(nbytes > 512u ? 512u : nbytes);
    s_ep2_ready = 1u;
}

static void ep3_out_cb(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)nbytes;
    usbd_ep_start_read(busid, ep, s_ep3_rx_buf, active_mps());
}

static void ep_in_cb(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    uint8_t idx = (uint8_t)(ep & 0x0Fu);
    (void)busid; (void)nbytes;
    if (idx < 5u) {
        s_tx_busy[idx] = 0u;
    }
}

static struct usbd_endpoint s_ep1_out = { .ep_addr = EP1_OUT_ADDR, .ep_cb = ep1_out_cb };
static struct usbd_endpoint s_ep1_in  = { .ep_addr = EP1_IN_ADDR,  .ep_cb = ep_in_cb   };
static struct usbd_endpoint s_ep2_out = { .ep_addr = EP2_OUT_ADDR, .ep_cb = ep2_out_cb };
static struct usbd_endpoint s_ep2_in  = { .ep_addr = EP2_IN_ADDR,  .ep_cb = ep_in_cb   };
static struct usbd_endpoint s_ep3_out = { .ep_addr = EP3_OUT_ADDR, .ep_cb = ep3_out_cb };
static struct usbd_endpoint s_ep3_in  = { .ep_addr = EP3_IN_ADDR,  .ep_cb = ep_in_cb   };

static void usbd_event_handler(uint8_t busid, uint8_t event)
{
    uint16_t mps;
    switch (event) {
        case USBD_EVENT_RESET:
            s_configured = 0u;
            s_bus_reset  = 1u;
            s_ep1_ready  = 0u;
            s_ep2_ready  = 0u;
            memset((void *)s_tx_busy, 0, sizeof(s_tx_busy));
            break;
        case USBD_EVENT_CONFIGURED:
            s_configured = 1u;
            s_ep1_ready  = 0u;
            s_ep2_ready  = 0u;
            memset((void *)s_tx_busy, 0, sizeof(s_tx_busy));
            mps = active_mps();
            usbd_ep_start_read(busid, EP1_OUT_ADDR, s_ep1_rx_buf, mps);
            usbd_ep_start_read(busid, EP2_OUT_ADDR, s_ep2_rx_buf, mps);
            usbd_ep_start_read(busid, EP3_OUT_ADDR, s_ep3_rx_buf, mps);
            break;
        default:
            break;
    }
}

/* ---- CherryUSB low-level CH32V30x USBHS speed & clock hooks ---- */
uint8_t usb_dc_ch32hs_want_high_speed(void)
{
#ifdef USB_FORCE_FS
    return 0u;
#else
    return (s_usb_mode == USB_MODE_DAP_HS_WINUSB) ? 1u : 0u;
#endif
}

void usb_dc_low_level_init(void)
{
    RCC_USBHSPLLCLKConfig(g_sysclk_using_hse ? RCC_HSBHSPLLCLKSource_HSE : RCC_HSBHSPLLCLKSource_HSI);
    RCC_USBHSConfig(RCC_USBPLL_Div2);
    RCC_USBHSPLLCKREFCLKConfig(RCC_USBHSPLLCKREFCLK_4M);
    RCC_USBCLK48MConfig(RCC_USBCLK48MCLKSource_USBPHY);
    RCC_USBHSPHYPLLALIVEcmd(ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_USBHS, ENABLE);
    NVIC_EnableIRQ(USBHS_IRQn);
}

/* ---- usb_transport.h implementation ---- */

static uint8_t resolve_boot_usb_mode(void)
{
    uint16_t magic;
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_PWR | RCC_APB1Periph_BKP, ENABLE);
    PWR_BackupAccessCmd(ENABLE);
    magic = BKP_ReadBackupRegister(BKP_DR1);
    if (magic == USB_MODE_MAGIC_RV_FS) {
        return USB_MODE_RV_FS;
    }
    if (magic == USB_MODE_MAGIC_DAP_HS) {
        return USB_MODE_DAP_HS_WINUSB;
    }
    return (USB_DEFAULT_MODE_HS_WINUSB) ? USB_MODE_DAP_HS_WINUSB : USB_MODE_RV_FS;
}

uint8_t usb_transport_get_mode(void)
{
    return s_usb_mode;
}

void usb_transport_switch_mode_and_reset(uint8_t mode)
{
    uint16_t magic = (mode == USB_MODE_DAP_HS_WINUSB) ? USB_MODE_MAGIC_DAP_HS : USB_MODE_MAGIC_RV_FS;
    tim_timeout_t to;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_PWR | RCC_APB1Periph_BKP, ENABLE);
    PWR_BackupAccessCmd(ENABLE);
    BKP_WriteBackupRegister(BKP_DR1, magic);
    (void)BKP_ReadBackupRegister(BKP_DR1);

    /* 等待当前 EP1/EP2 IN 应答发完后再断开 USB, 避免主机读不到切换确认包 */
    tim_timeout_start_ms(&to, 50uL);
    while ((!usb_transport_ep_tx_ready(1u) || !usb_transport_ep_tx_ready(2u)) &&
           !tim_timeout_expired(&to)) {
    }
    Delay_Ms(5);
    NVIC_DisableIRQ(USBHS_IRQn);
    usbd_deinitialize(USBD_BUS_ID);
    Delay_Ms(60);
    *(volatile uint32_t *)0xE000E048 = 0xBEEF0080uL;
    for (;;) {}
}

void usb_transport_init(void)
{
    s_usb_mode   = resolve_boot_usb_mode();
    s_configured = 0u;
    s_bus_reset  = 0u;
    s_ep1_ready  = 0u;
    s_ep2_ready  = 0u;
    memset((void *)s_tx_busy, 0, sizeof(s_tx_busy));

    usbd_desc_register(USBD_BUS_ID,
        (s_usb_mode == USB_MODE_DAP_HS_WINUSB) ? &s_usb_desc_dap : &s_usb_desc_rv);

    usbd_add_interface(USBD_BUS_ID, &s_intf_rv);
    usbd_add_endpoint(USBD_BUS_ID, &s_ep2_in);
    usbd_add_endpoint(USBD_BUS_ID, &s_ep2_out);
    usbd_add_endpoint(USBD_BUS_ID, &s_ep1_in);
    usbd_add_endpoint(USBD_BUS_ID, &s_ep1_out);

    usbd_add_interface(USBD_BUS_ID, usbd_cdc_acm_init_intf(USBD_BUS_ID, &s_intf_cdc_comm));
    usbd_add_interface(USBD_BUS_ID, usbd_cdc_acm_init_intf(USBD_BUS_ID, &s_intf_cdc_data));
    usbd_add_endpoint(USBD_BUS_ID, &s_ep3_in);
    usbd_add_endpoint(USBD_BUS_ID, &s_ep3_out);

    usbd_initialize(USBD_BUS_ID, USBHS_BASE, usbd_event_handler);
}

void usb_transport_irq_lock(void)
{
    NVIC_DisableIRQ(USBHS_IRQn);
    s_irq_lock_depth++;
}

void usb_transport_irq_unlock(void)
{
    if (s_irq_lock_depth > 0u) {
        s_irq_lock_depth--;
        if (s_irq_lock_depth == 0u) {
            NVIC_EnableIRQ(USBHS_IRQn);
        }
    }
}

uint16_t usb_transport_bulk_mps(void)
{
    return active_mps();
}

uint8_t usb_transport_ep_tx_ready(uint8_t ep)
{
    if (!s_configured || ep < 1u || ep > 3u) return 0u;
    return (s_tx_busy[ep] == 0u) ? 1u : 0u;
}

void usb_transport_ep_send(uint8_t ep, const uint8_t *data, uint16_t len)
{
    uint8_t *tx_buf = NULL;
    uint16_t mps;

    if (ep == 1u)      tx_buf = s_ep1_tx_buf;
    else if (ep == 2u) tx_buf = s_ep2_tx_buf;
    else if (ep == 3u) tx_buf = s_ep3_tx_buf;
    else return;

    usb_transport_irq_lock();
    if (!s_configured) {
        usb_transport_irq_unlock();
        return;
    }
    mps = active_mps();
    if (len > mps) len = mps;
    if (len > 0u && data != NULL) {
        memcpy(tx_buf, data, len);
    }
    s_tx_busy[ep] = 1u;
    if (usbd_ep_start_write(USBD_BUS_ID, (uint8_t)(0x80u | ep), tx_buf, len) != 0) {
        s_tx_busy[ep] = 0u;
    }
    usb_transport_irq_unlock();
}

void usb_transport_ep_rx_rearm(uint8_t ep)
{
    uint16_t mps;

    usb_transport_irq_lock();
    if (!s_configured) {
        usb_transport_irq_unlock();
        return;
    }
    mps = active_mps();
    if (ep == 1u) {
        s_ep1_ready = 0u;
        (void)usbd_ep_start_read(USBD_BUS_ID, EP1_OUT_ADDR, s_ep1_rx_buf, mps);
    } else if (ep == 2u) {
        s_ep2_ready = 0u;
        (void)usbd_ep_start_read(USBD_BUS_ID, EP2_OUT_ADDR, s_ep2_rx_buf, mps);
    }
    usb_transport_irq_unlock();
}

uint8_t *usb_transport_ep_rx_buf(uint8_t ep)
{
    if (ep == 1u) return s_ep1_rx_buf;
    if (ep == 2u) return s_ep2_rx_buf;
    return NULL;
}

void usb_transport_poll_events(usb_rx_events_t *ev)
{
    ev->bus_reset = 0u;
    ev->ep1_ready = 0u;
    ev->ep1_len   = 0u;
    ev->ep2_ready = 0u;
    ev->ep2_len   = 0u;

    usb_transport_irq_lock();
    if (s_bus_reset) {
        s_bus_reset   = 0u;
        ev->bus_reset = 1u;
    }
    if (s_ep1_ready) {
        ev->ep1_ready = 1u;
        ev->ep1_len   = s_ep1_len;
        s_ep1_ready   = 0u;
    }
    if (s_ep2_ready) {
        ev->ep2_ready = 1u;
        ev->ep2_len   = s_ep2_len;
        s_ep2_ready   = 0u;
    }
    usb_transport_irq_unlock();
}
