#ifndef CHERRYUSB_CONFIG_H
#define CHERRYUSB_CONFIG_H

/* ================ USB common Configuration ================ */
#define CONFIG_USB_PRINTF(...)
#ifndef CONFIG_USB_DBG_LEVEL
#define CONFIG_USB_DBG_LEVEL 0
#endif

#define CONFIG_USB_ALIGN_SIZE 4

/* CH32V30x (QingKe V4) has no D-cache; leave empty so buffers live in .bss/.data */
#define USB_NOCACHE_RAM_SECTION

/* Use libc memcpy to keep Flash footprint compact */
#define CONFIG_USB_MEMCPY_DISABLE

/* ================= USB Device Stack Configuration ================ */
/* Cold-boot default mode (overridable via -DUSB_DEFAULT_MODE_HS_WINUSB=1):
 *   0 = PID 0x8010 (USB Full-Speed MPS=64, official WCH-LinkRV / wlink compatible)
 *   1 = PID 0x8012 (USB High-Speed 480Mbps MPS=512, MS OS 2.0 WinUSB + RV-DAP)
 * Runtime switching via `wlink mode-switch` (0xFF-41) or `0x0D-F3` persists across
 * soft reset in BKP->DATAR1. Define -DUSB_FORCE_FS to lock PHY to Full-Speed. */
#ifndef USB_DEFAULT_MODE_HS_WINUSB
#define USB_DEFAULT_MODE_HS_WINUSB 0
#endif

#ifndef USB_FORCE_FS
#define CONFIG_USB_HS
#endif

#ifndef CONFIG_USBDEV_MAX_BUS
#define CONFIG_USBDEV_MAX_BUS 1
#endif

#ifndef CONFIG_USBDEV_EP_NUM
#define CONFIG_USBDEV_EP_NUM 5
#endif

#define USB_NUM_BIDIR_ENDPOINTS 5

#ifndef CONFIG_USBDEV_REQUEST_BUFFER_LEN
#define CONFIG_USBDEV_REQUEST_BUFFER_LEN 256
#endif

#ifndef CONFIG_USBDEV_EP0_MAX_SIZE
#define CONFIG_USBDEV_EP0_MAX_SIZE 64
#endif

#define CONFIG_USBDEV_ADVANCE_DESC

#endif /* CHERRYUSB_CONFIG_H */
