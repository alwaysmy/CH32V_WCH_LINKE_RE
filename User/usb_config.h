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
#define USB_FORCE_FS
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
