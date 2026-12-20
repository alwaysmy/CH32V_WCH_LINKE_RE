/********************************** (C) COPYRIGHT *******************************
 * File Name          : ch32v30x_usbhs_device.c
 * Author             : WCH
 * Version            : V1.0.0
 * Date               : 2024/03/05
 * Description        : USBHS
*********************************************************************************
* Copyright (c) 2021 Nanjing Qinheng Microelectronics Co., Ltd.
* Attention: This software (modified or not) and binary are used for 
* microcontroller manufactured by Nanjing Qinheng Microelectronics.
*******************************************************************************/
#include "ch32v30x_usbhs_device.h"
#include "usb_transport.h"
#include "config.h"

#define Version_Num   0x0100   //V0100

void USBHS_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));

__attribute__ ((aligned(4))) UINT8 Ep0Buffer[USBHS_UEP0_SIZE]; 
__attribute__ ((aligned(4))) UINT8 Ep1Buffer[USBHS_MAX_PACK_SIZE * 2]; 
__attribute__ ((aligned(4))) UINT8 Ep2Buffer[USBHS_MAX_PACK_SIZE * 2]; 
__attribute__ ((aligned(4))) UINT8 Ep3Buffer[USBHS_MAX_PACK_SIZE * 2]; 
#define pMySetupReqPak        ((PUSB_SETUP_REQ)Ep0Buffer)
const UINT8 *pDescr;
volatile UINT8 USBHS_Dev_SetupReqCode = 0xFF; 
volatile UINT16 USBHS_Dev_SetupReqLen = 0x00; 
volatile UINT8 USBHS_Dev_SetupReqValueH = 0x00; 
volatile UINT8 USBHS_Dev_Config = 0x00; 
volatile UINT8 USBHS_Dev_Address = 0x00; 
volatile UINT8 USBHS_Dev_SleepStatus = 0x00; 
volatile UINT8 USBHS_Dev_EnumStatus = 0x00; 
volatile UINT8 USBHS_Dev_Endp0_Tog = 0x01; 
volatile UINT8 USBHS_Dev_Speed = 0x01; 
volatile UINT8 USBHS_Int_Flag = 0x00; 

volatile u8 EP1_OUT_Flag = 0;
volatile u8 EP2_OUT_Flag = 0;
volatile u8 EP1_RX_Consuming = 0;
volatile u8 EP2_RX_Consuming = 0;
volatile u8 USBHS_Bus_Reset_Flag = 0;
static volatile uint32_t s_usb_irq_lock_depth = 0;
volatile u16 EP1_Rx_Cnt = 0, EP2_Rx_Cnt = 0, EP3_Rx_Cnt = 0;
/******************************************************************************/
/* WCH-LinkE USB device descriptor (VID=1A86 PID=8012, USB 2.01 for BOS/MS OS 2.0) */
UINT8 MyDevDescr[18] = {
    0x12, 0x01,                     /* bLength, bDescriptorType */
    0x01, 0x02,                     /* bcdUSB = 2.01 (required for Windows BOS/MS OS 2.0) */
    0xEF, 0x02, 0x01, 0x40,         /* bDeviceClass=Misc, Sub=2(common), Proto=1(IAD), bMaxPacket=64 */
    0x86, 0x1A,                     /* idVendor = 0x1A86 (WCH) */
    0x12, 0x80,                     /* idProduct = 0x8012 (WCH-LinkE USB2) */
    0x22, 0x02,                     /* bcdDevice = 2.22 */
    0x01, 0x02, 0x03, 0x01          /* iManufacturer, iProduct, iSerial, bNumConfigurations */
};

/* WCH-LinkE USB2.0 FS Config (98B, 3 interfaces, 500mA)
 * IF0: WinUSB CMSIS-DAP - EP2 OUT(B64) + EP3 IN(B64)
 * IAD: IF1+IF2 -> CDC-ACM
 * IF1: CDC Data - EP3 OUT(B64) + EP1 IN(B64)
 * IF2: CDC Comm - EP4 IN(Interrupt,B64) + CDC func descriptors
 */
const UINT8 MyCfgDescr_FS[] = {
    0x09,0x02,0x62,0x00,0x03,0x01,0x00,0x80,0xFA,
    0x09,0x04,0x00,0x00,0x02,0xFF,0x00,0x00,0x04,
    0x07,0x05,0x02,0x02,0x40,0x00,0x00,
    0x07,0x05,0x83,0x02,0x40,0x00,0x00,
    0x08,0x0B,0x01,0x02,0x02,0x02,0x01,0x04,
    0x09,0x04,0x01,0x00,0x02,0x0A,0x00,0x00,0x00,
    0x07,0x05,0x03,0x02,0x40,0x00,0x00,
    0x07,0x05,0x81,0x02,0x40,0x00,0x00,
    0x09,0x04,0x02,0x00,0x01,0x02,0x02,0x01,0x00,
    0x05,0x24,0x00,0x10,0x01,
    0x05,0x24,0x01,0x00,0x01,
    0x04,0x24,0x02,0x02,
    0x05,0x24,0x06,0x02,0x01,
    0x07,0x05,0x84,0x03,0x40,0x00,0x01,
};

/* WCH-LinkE USB2.0 HS Config (98B, Bulk MPS=512B per USB 2.0 HS spec) */
const UINT8 MyCfgDescr_HS[] = {
    0x09,0x02,0x62,0x00,0x03,0x01,0x00,0x80,0xFA,
    0x09,0x04,0x00,0x00,0x02,0xFF,0x00,0x00,0x04,
    0x07,0x05,0x02,0x02,0x00,0x02,0x00,
    0x07,0x05,0x83,0x02,0x00,0x02,0x00,
    0x08,0x0B,0x01,0x02,0x02,0x02,0x01,0x04,
    0x09,0x04,0x01,0x00,0x02,0x0A,0x00,0x00,0x00,
    0x07,0x05,0x03,0x02,0x00,0x02,0x00,
    0x07,0x05,0x81,0x02,0x00,0x02,0x00,
    0x09,0x04,0x02,0x00,0x01,0x02,0x02,0x01,0x00,
    0x05,0x24,0x00,0x10,0x01,
    0x05,0x24,0x01,0x00,0x01,
    0x04,0x24,0x02,0x02,
    0x05,0x24,0x06,0x02,0x01,
    0x07,0x05,0x84,0x03,0x40,0x00,0x04,
};

/* Config descriptor 2 — 官方原生 vendor 配置 (逐字节取自 v2 固件 0x1C9E0)
 * IF0: FF/80/0x55 vendor 4 端点 (EP1 OUT cmd / EP1 IN resp / EP2 OUT bulk / EP2 IN readback)
 * IF1: CDC-Comm(EP4 IN) IF2: CDC-Data(EP3 IN/OUT); 100mA
 * 两套配置 bConfigurationValue 均为 1, 固件同时使能全部端点, 按主机加载的驱动
 * 自然分流: WCH 原生驱动走本配置 (McuCompilerDll/minichlink 路径) */
const UINT8 MyCfgDescr_Vendor[120] = {
    0x09,0x02,0x78,0x00,0x03,0x01,0x00,0x80,0x32,0x08,0x0B,0x00,
    0x01,0xFF,0x00,0x00,0x05,0x09,0x04,0x00,0x00,0x04,0xFF,0x80,
    0x55,0x05,0x07,0x05,0x82,0x02,0x40,0x00,0x00,0x07,0x05,0x02,
    0x02,0x40,0x00,0x00,0x07,0x05,0x81,0x02,0x40,0x00,0x00,0x07,
    0x05,0x01,0x02,0x40,0x00,0x00,0x08,0x0B,0x01,0x02,0x02,0x02,
    0x01,0x06,0x09,0x04,0x01,0x00,0x01,0x02,0x02,0x01,0x00,0x05,
    0x24,0x00,0x10,0x01,0x05,0x24,0x01,0x00,0x01,0x04,0x24,0x02,
    0x02,0x05,0x24,0x06,0x01,0x02,0x07,0x05,0x84,0x03,0x40,0x00,
    0x01,0x09,0x04,0x02,0x00,0x02,0x0A,0x00,0x00,0x00,0x07,0x05,
    0x83,0x02,0x40,0x00,0x00,0x07,0x05,0x03,0x02,0x40,0x00,0x00,
};

/* USB 2.0 High-Speed (480 Mbps) 原生 vendor 配置: Bulk 端点 MPS=512B */
const UINT8 MyCfgDescr_Vendor_HS[120] = {
    0x09,0x02,0x78,0x00,0x03,0x01,0x00,0x80,0x32,0x08,0x0B,0x00,
    0x01,0xFF,0x00,0x00,0x05,0x09,0x04,0x00,0x00,0x04,0xFF,0x80,
    0x55,0x05,0x07,0x05,0x82,0x02,0x00,0x02,0x00,0x07,0x05,0x02,
    0x02,0x00,0x02,0x00,0x07,0x05,0x81,0x02,0x00,0x02,0x00,0x07,
    0x05,0x01,0x02,0x00,0x02,0x00,0x08,0x0B,0x01,0x02,0x02,0x02,
    0x01,0x06,0x09,0x04,0x01,0x00,0x01,0x02,0x02,0x01,0x00,0x05,
    0x24,0x00,0x10,0x01,0x05,0x24,0x01,0x00,0x01,0x04,0x24,0x02,
    0x02,0x05,0x24,0x06,0x01,0x02,0x07,0x05,0x84,0x03,0x40,0x00,
    0x04,0x09,0x04,0x02,0x00,0x02,0x0A,0x00,0x00,0x00,0x07,0x05,
    0x83,0x02,0x00,0x02,0x00,0x07,0x05,0x03,0x02,0x00,0x02,0x00,
};


/* WCH-LinkE string descriptors */
const UINT8 MyLangDescr[] = { 0x04, 0x03, 0x09, 0x04 };

const UINT8 MyManuInfo[] = {
    0x0E, 0x03,
    'w', 0x00, 'c', 0x00, 'h', 0x00, '.', 0x00,
    'c', 0x00, 'n', 0x00,
};

const UINT8 MyProdInfo[] = {
    0x12, 0x03,
    'W', 0x00, 'C', 0x00, 'H', 0x00, '-', 0x00,
    'L', 0x00, 'i', 0x00, 'n', 0x00, 'k', 0x00,
};

const UINT8 MySerNumInfo[] = {
    0x1A, 0x03,
    '0', 0x00, '0', 0x00, '0', 0x00, '1', 0x00,
    'A', 0x00, '0', 0x00, '0', 0x00, '0', 0x00,
    '0', 0x00, '0', 0x00, '0', 0x00, '2', 0x00,
};

/* Interface string: "WCH CMSIS-DAP" (index 4, composite DAP config index 1 only) */
const UINT8 MyIfcInfo[] = {
    0x1C, 0x03,
    'W',0x00,'C',0x00,'H',0x00,' ',0x00,
    'C',0x00,'M',0x00,'S',0x00,'I',0x00,
    'S',0x00,'-',0x00,'D',0x00,'A',0x00,
    'P',0x00,
};

/* Interface string: "WCH-LinkE RV-DAP" (index 5, native RV config index 0 IF0) */
const UINT8 MyIfcRVInfo[] = {
    0x22, 0x03,
    'W',0x00,'C',0x00,'H',0x00,'-',0x00,
    'L',0x00,'i',0x00,'n',0x00,'k',0x00,
    'E',0x00,' ',0x00,'R',0x00,'V',0x00,
    '-',0x00,'D',0x00,'A',0x00,'P',0x00,
};

/* Interface string: "WCH-LinkE CDC" (index 6, CDC-ACM IAD) */
const UINT8 MyIfcCDCInfo[] = {
    0x1C, 0x03,
    'W',0x00,'C',0x00,'H',0x00,'-',0x00,
    'L',0x00,'i',0x00,'n',0x00,'k',0x00,
    'E',0x00,' ',0x00,'C',0x00,'D',0x00,
    'C',0x00,
};

/* USB device qualified descriptor */
const UINT8 MyUSBQUADesc[] = { 0x0A, 0x06, 0x00, 0x02, 0xFF, 0x00, 0xFF, 0x40,
        0x01, 0x00, };

/* BOS Descriptor (33B): MS OS 2.0 Platform Capability Descriptor
 * UUID = {D8DD60DF-4589-4CC7-9CD2-659D9E648A9F}, bMS_VendorCode = 0x02,
 * wMSOSDescriptorSetTotalLength = 0x00AA (170B, matches official @0x1C87C) */
#define MS_OS_20_VENDOR_CODE    0x02u

const UINT8 MyBOSDesc[33] = {
    0x05, 0x0F, 0x21, 0x00, 0x01,   /* BOS header: wTotalLength=33, bNumDeviceCaps=1 */
    0x1C, 0x10, 0x05, 0x00,         /* Platform Capability: bLength=28, type=0x10, cap=PLATFORM */
    0xDF, 0x60, 0xDD, 0xD8, 0x89, 0x45, 0xC7, 0x4C,
    0x9C, 0xD2, 0x65, 0x9D, 0x9E, 0x64, 0x8A, 0x9F,
    0x00, 0x00, 0x03, 0x06,         /* dwWindowsVersion = 0x06030000 (Win 8.1+) */
    0xAA, 0x00,                     /* wMSOSDescriptorSetTotalLength = 170 */
    MS_OS_20_VENDOR_CODE,           /* bMS_VendorCode = 0x02 */
    0x00                            /* bAltEnumCode = 0 */
};

/* MS OS 2.0 Descriptor Set (170B = 0x00AA, byte-for-byte from official v2 @0x1C87C..0x1C925)
 * Binds IF0 (bFirstInterface=0, WinUSB vendor/DAP in both cfg index0 & index1) to WINUSB
 * with CMSIS-DAP v2 DeviceInterfaceGUIDs {CDB3B5AD-293B-4663-AA36-1AAE46463776} */
static const UINT8 MyMSOS20_DescSet[170] = {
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

/* WinUSB WCID (MS OS 1.0) descriptors */
/* OS String Descriptor �� index 0xEE, signature "MSFT100" */
static const UINT8 MyOSStringDesc[] = {
    0x12, 0x03,
    'M',0x00,'S',0x00,'F',0x00,'T',0x00,'1',0x00,'0',0x00,'0',0x00,
    0x01,   /* bMS_VendorCode */
    0x00    /* bPad */
};

/* Extended Compat ID Descriptor �� tells Windows to use WinUSB */
static const UINT8 MyWinUSB_CompatID[] = {
    0x28, 0x00, 0x00, 0x00,          /* dwLength = 40 */
    0x00, 0x01,                        /* bcdVersion = 1.00 */
    0x04, 0x00,                        /* wIndex = 4 */
    0x01,                              /* bCount = 1 */
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, /* Reserved(7) */
    0x00,                              /* bFirstInterfaceNumber */
    0x01,                              /* bReserved */
    'W','I','N','U','S','B',0x00,0x00, /* CompatibleID[8] */
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00, /* SubCompatibleID[8] */
    0x00,0x00,0x00,0x00,0x00,0x00      /* Reserved(6) */
};

/* Extended Properties �� DeviceInterfaceGUID for WinUSB */
static const UINT8 MyWinUSB_Properties[] = {
    0x8E,0x00,0x00,0x00,              /* dwLength = 142 */
    0x00,0x01,                          /* bcdVersion = 1.00 */
    0x05,0x00,                          /* wIndex = 5 */
    0x01,0x00,                          /* wCount = 1 */
    /* Property section */
    0x84,0x00,0x00,0x00,              /* dwSize = 132 */
    0x01,0x00,0x00,0x00,              /* dwPropertyDataType = 1 (REG_SZ) */
    0x28,0x00,                          /* wPropertyNameLength = 40 */
    /* bPropertyName: "DeviceInterfaceGUID" (Unicode, not null-terminated) */
    'D',0x00,'e',0x00,'v',0x00,'i',0x00,'c',0x00,'e',0x00,
    'I',0x00,'n',0x00,'t',0x00,'e',0x00,'r',0x00,'f',0x00,
    'a',0x00,'c',0x00,'e',0x00,'G',0x00,'U',0x00,'I',0x00,
    'D',0x00,0x00,0x00,                                /* null terminator */
    0x4E,0x00,                          /* wPropertyDataLength = 78 */
    /* bPropertyData: "{88BAE032-5A81-49F0-BC3D-A4FF138216D6}" (Unicode, null-terminated) */
    '{',0x00,'8',0x00,'8',0x00,'B',0x00,'A',0x00,'E',0x00,
    '0',0x00,'3',0x00,'2',0x00,'-',0x00,'5',0x00,'A',0x00,
    '8',0x00,'1',0x00,'-',0x00,'4',0x00,'9',0x00,'F',0x00,
    '0',0x00,'-',0x00,'B',0x00,'C',0x00,'3',0x00,'D',0x00,
    '-',0x00,'A',0x00,'4',0x00,'F',0x00,'F',0x00,'1',0x00,
    '3',0x00,'8',0x00,'2',0x00,'1',0x00,'6',0x00,'D',0x00,
    '6',0x00,'}',0x00,0x00,0x00        /* null terminator */
};

/* USB high speed mode, other speed configuration descriptors */
UINT8 TAB_USB_HS_OSC_DESC[sizeof(MyCfgDescr_FS)] = { 0x09, 0x07, /* Other parts are copied by the program */
};

/*********************************************************************
 * @fn      USBHS_RCC_Init
 *
 * @brief   Initializes the clock for USB2.0 High speed device.
 *
 * @return  none
 */
void USBHS_RCC_Init(void) {
    RCC_USBHSPLLCLKConfig(g_sysclk_using_hse ? RCC_HSBHSPLLCLKSource_HSE : RCC_HSBHSPLLCLKSource_HSI);
    RCC_USBHSConfig(RCC_USBPLL_Div2);
    RCC_USBHSPLLCKREFCLKConfig(RCC_USBHSPLLCKREFCLK_4M);
    RCC_USBCLK48MConfig(RCC_USBCLK48MCLKSource_USBPHY);
    RCC_USBHSPHYPLLALIVEcmd(ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_USBHS, ENABLE);
}

/*********************************************************************
 * @fn      USBHS_Device_Endp_Init
 *
 * @brief   USBHS Device Endp Init
 *
 * @return  none
 */
void USBHS_Device_Endp_Init(void) {
 
    USBHSD->ENDP_CONFIG = USBHS_EP0_T_EN | USBHS_EP0_R_EN | USBHS_EP1_T_EN
            | USBHS_EP2_T_EN | USBHS_EP1_R_EN | USBHS_EP2_R_EN | USBHS_EP3_T_EN
            | USBHS_EP3_R_EN | USBHS_EP4_T_EN | USBHS_EP4_R_EN;

    USBHSD->ENDP_TYPE = 0x00;

    USBHSD->BUF_MODE = 0x00;

    USBHSD->UEP0_MAX_LEN = 64;
    USBHSD->UEP1_MAX_LEN = USBHS_MAX_PACK_SIZE;
    USBHSD->UEP2_MAX_LEN = USBHS_MAX_PACK_SIZE;
    USBHSD->UEP3_MAX_LEN = USBHS_MAX_PACK_SIZE;
    USBHSD->UEP4_MAX_LEN = 64;
    USBHSD->UEP5_MAX_LEN = 512;
    USBHSD->UEP6_MAX_LEN = 512;
    USBHSD->UEP7_MAX_LEN = 512;
    USBHSD->UEP8_MAX_LEN = 512;
    USBHSD->UEP9_MAX_LEN = 512;
    USBHSD->UEP10_MAX_LEN = 512;
    USBHSD->UEP11_MAX_LEN = 512;
    USBHSD->UEP12_MAX_LEN = 512;
    USBHSD->UEP13_MAX_LEN = 512;
    USBHSD->UEP14_MAX_LEN = 512;
    USBHSD->UEP15_MAX_LEN = 512;

    USBHSD->UEP0_DMA = (UINT32) (UINT8 *) Ep0Buffer;
    USBHSD->UEP1_RX_DMA = (UINT32) (UINT8 *) Ep1Buffer;
    USBHSD->UEP1_TX_DMA = (UINT32) (UINT8 *) (&Ep1Buffer[USBHS_MAX_PACK_SIZE]);
    USBHSD->UEP2_RX_DMA = (UINT32) (UINT8 *) Ep2Buffer;
    USBHSD->UEP2_TX_DMA = (UINT32) (UINT8 *) (&Ep2Buffer[USBHS_MAX_PACK_SIZE]);
    USBHSD->UEP3_RX_DMA = (UINT32) (UINT8 *) Ep3Buffer;
    USBHSD->UEP3_TX_DMA = (UINT32) (UINT8 *) (&Ep3Buffer[USBHS_MAX_PACK_SIZE]);

    USBHSD->UEP0_TX_LEN = 0;
    USBHSD->UEP0_TX_CTRL = USBHS_EP_T_RES_NAK;
    USBHSD->UEP0_RX_CTRL = USBHS_EP_R_RES_ACK;

    USBHSD->UEP1_TX_LEN = 0;
    USBHSD->UEP1_TX_CTRL = USBHS_EP_T_RES_NAK;
    USBHSD->UEP1_RX_CTRL = USBHS_EP_R_RES_ACK;

    USBHSD->UEP2_TX_LEN = 0;
    USBHSD->UEP2_TX_CTRL = USBHS_EP_T_RES_NAK;
    USBHSD->UEP2_RX_CTRL = USBHS_EP_R_RES_ACK;

    USBHSD->UEP3_TX_LEN = 0;
    USBHSD->UEP3_TX_CTRL = USBHS_EP_T_RES_NAK;
    USBHSD->UEP3_RX_CTRL = USBHS_EP_R_RES_ACK;

    USBHSD->UEP4_TX_LEN = 0;
    USBHSD->UEP4_TX_CTRL = USBHS_EP_T_RES_NAK;
    USBHSD->UEP4_RX_CTRL = USBHS_EP_R_RES_ACK;
}

/*********************************************************************
 * @fn      USBHS_Device_Init
 *
 * @brief   USBHS Device Init
 *
 * @return  none
 */
void USBHS_Device_Init(FunctionalState sta) {
    if (sta) {
        USBHSD->HOST_CTRL = 0x00;
        USBHSD->HOST_CTRL = USBHS_SUSPENDM;

        USBHSD->CONTROL = 0x00;
#if IF_FULL_SPEED
        USBHSD->CONTROL = USBHS_DMA_EN | USBHS_INT_BUSY_EN | USBHS_FULL_SPEED;
#else
        USBHSD->CONTROL = USBHS_DMA_EN | USBHS_INT_BUSY_EN | USBHS_HIGH_SPEED;
#endif

        USBHSD->INT_EN = 0;
        USBHSD->INT_EN = USBHS_SETUP_ACT_EN | USBHS_TRANSFER_EN
                | USBHS_DETECT_EN | USBHS_SUSPEND_EN;

        /* ALL endpoint enable */
        USBHSD->ENDP_CONFIG = 0xffffffff;

        USBHS_Device_Endp_Init();
        Delay_Us(10);

        USBHSD->CONTROL |= USBHS_DEV_PU_EN;
    } else {
        USBHSD->CONTROL &= ~USBHS_DEV_PU_EN;
        USBHSD->CONTROL |= USBHS_ALL_CLR | USBHS_FORCE_RST;
    }
}

/*********************************************************************
 * @fn      USBHS_Device_SetAddress
 *
 * @brief   USBHS Device SetAddress
 *
 * @return  none
 */
void USBHS_Device_SetAddress(UINT32 address) {
    USBHSD->DEV_AD = 0;
    USBHSD->DEV_AD = address & 0xff;
}

/*********************************************************************
 * @fn      USBHS_IRQHandler
 *
 * @brief   This function handles USBHS exception.
 *
 * @return  none
 */
void USBHS_IRQHandler(void) {
    UINT32 end_num;
    UINT32 rx_token;
    UINT16 len = 0x00;
    UINT8 errflag = 0x00;
    UINT8 chtype;

    USBHS_Int_Flag = USBHSD->INT_FG;

    if (USBHS_Int_Flag & USBHS_TRANSFER_FLAG) {
        /* Endpoint transport handling */
        end_num = (USBHSD->INT_ST) & MASK_UIS_ENDP;
        rx_token = (((USBHSD->INT_ST) & MASK_UIS_TOKEN) >> 4) & 0x03;
        /* 00: OUT, 01:SOF, 10:IN, 11:SETUP */
        if (end_num == 0) {
            /* process of endpoint 0 */
            if (rx_token == PIDhs_IN) {
                /* Upload successfully interrupted for endpoint 0 */
                switch (USBHS_Dev_SetupReqCode) {
                case USB_GET_DESCRIPTOR:
                case 0x20:
                case MS_OS_20_VENDOR_CODE: /* MS OS 2.0 multi-packet continuation */
                case 0x01: /* WCID vendor request �� multi-packet continuation */ {
                    len = USBHS_Dev_SetupReqLen >= USBHS_UEP0_SIZE ?
                            USBHS_UEP0_SIZE : USBHS_Dev_SetupReqLen;
                    if (pDescr != NULL && len > 0u) {
                        memcpy(Ep0Buffer, pDescr, len);
                        pDescr += len;
                    }
                    USBHS_Dev_SetupReqLen -= len;
                    USBHSD->UEP0_TX_LEN = len;
                    USBHSD->UEP0_TX_CTRL ^= USBHS_EP_T_TOG_1;
                    break;
                }

                case USB_SET_ADDRESS:
                    USBHS_Device_SetAddress(USBHS_Dev_Address);
                    USBHSD->UEP0_TX_LEN = 0;
                    USBHSD->UEP0_TX_CTRL = USBHS_EP_T_RES_NAK;
                    USBHSD->UEP0_RX_CTRL = USBHS_EP_R_RES_ACK;
                    break;

                default:
                    USBHSD->UEP0_TX_LEN = 0;
                    USBHSD->UEP0_TX_CTRL = USBHS_EP_T_RES_NAK;
                    USBHSD->UEP0_RX_CTRL = USBHS_EP_R_RES_ACK;
                    pDescr = NULL;
                    break;
                }
            } else if (rx_token == PIDhs_OUT) {
                USBHSD->UEP0_TX_LEN = 0;
                USBHSD->UEP0_TX_CTRL |= USBHS_EP_T_RES_ACK;
                USBHSD->UEP0_RX_CTRL |= USBHS_EP_R_RES_ACK;
            }
        } else if (end_num == 1) {
            if (rx_token == PIDhs_IN) {
                USBHSD->UEP1_TX_LEN = 0;
                USBHSD->UEP1_TX_CTRL ^= USBHS_EP_T_TOG_1;
                USBHSD->UEP1_TX_CTRL = (USBHSD->UEP1_TX_CTRL
                        & (~USBHS_EP_T_RES_MASK)) | USBHS_EP_T_RES_NAK;
            } else if (rx_token == PIDhs_OUT) {
                if (USBHSD->INT_ST & USBHS_DEV_UIS_TOG_OK) {
                    USBHSD->UEP1_RX_CTRL ^= USBHS_EP_R_TOG_1;
                    EP1_Rx_Cnt = USBHSD->RX_LEN;
                    EP1_OUT_Flag = 1;
                    USBHSD->UEP1_RX_CTRL = (USBHSD->UEP1_RX_CTRL
                            & (~USBHS_EP_R_RES_MASK)) | USBHS_EP_R_RES_NAK;
                }

            }
        } else if (end_num == 2) {
            if (rx_token == PIDhs_IN) {

                len = USBHSD->UEP2_TX_LEN;

                USBHSD->UEP2_TX_CTRL ^= USBHS_EP_T_TOG_1;

                USBHSD->UEP2_TX_CTRL = (USBHSD->UEP2_TX_CTRL
                        & (~USBHS_EP_T_RES_MASK)) | USBHS_EP_T_RES_NAK;

            } else if (rx_token == PIDhs_OUT) {

                if (USBHSD->INT_ST & USBHS_DEV_UIS_TOG_OK) {
                    USBHSD->UEP2_RX_CTRL ^= USBHS_EP_R_TOG_1;
                    EP2_Rx_Cnt = USBHSD->RX_LEN;
                    EP2_OUT_Flag = 1;
                    /* 置 NAK 保护 Ep2Buffer, 由主循环消费完后重挂 ACK */
                    USBHSD->UEP2_RX_CTRL = (USBHSD->UEP2_RX_CTRL
                            & (~USBHS_EP_R_RES_MASK)) | USBHS_EP_R_RES_NAK;
                    DevEPhs_OUT_Deal(EP2_Rx_Cnt);
                }

            }
        } else if (end_num == 3) {
            if (rx_token == PIDhs_IN) {
                USBHSD->UEP3_TX_LEN = 0;
                USBHSD->UEP3_TX_CTRL ^= USBHS_EP_T_TOG_1;
                USBHSD->UEP3_TX_CTRL = (USBHSD->UEP3_TX_CTRL
                        & (~USBHS_EP_T_RES_MASK)) | USBHS_EP_T_RES_NAK;
            } else if (rx_token == PIDhs_OUT) {
                if (USBHSD->INT_ST & USBHS_DEV_UIS_TOG_OK) {
                    USBHSD->UEP3_RX_CTRL ^= USBHS_EP_R_TOG_1;
                    EP3_Rx_Cnt = USBHSD->RX_LEN;
                    USBHSD->UEP3_RX_CTRL = (USBHSD->UEP3_RX_CTRL
                            & (~USBHS_EP_R_RES_MASK)) | USBHS_EP_R_RES_ACK;
                }
            }
        } else if (end_num == 4) {
            if (rx_token == PIDhs_IN) {
                USBHSD->UEP4_TX_LEN = 0;
                USBHSD->UEP4_TX_CTRL ^= USBHS_EP_T_TOG_1;
                USBHSD->UEP4_TX_CTRL = (USBHSD->UEP4_TX_CTRL
                        & (~USBHS_EP_T_RES_MASK)) | USBHS_EP_T_RES_NAK;
            }
        }
        USBHSD->INT_FG = USBHS_TRANSFER_FLAG;
    } else if (USBHS_Int_Flag & USBHS_SETUP_FLAG) {
        /* SETUP package processing */
        USBHS_Dev_SetupReqLen = pMySetupReqPak->wLength;
        USBHS_Dev_SetupReqCode = pMySetupReqPak->bRequest;
        chtype = pMySetupReqPak->bRequestType;
        len = 0x00;
        errflag = 0x00;

        /* Determine whether the current request is a standard request or another request */
        if (( pMySetupReqPak->bRequestType & USB_REQ_TYP_MASK)
                != USB_REQ_TYP_STANDARD) {
            /* Other requests, such as class requests, vendor requests, etc. */
            if ( pMySetupReqPak->bRequestType & 0x40) {
                /* Vendor request */
                switch (USBHS_Dev_SetupReqCode) {
                case 0x01: /* bMS_VendorCode �� WCID */
                    if (pMySetupReqPak->wIndex == 0x0004) {
                        pDescr = MyWinUSB_CompatID;
                        len = sizeof(MyWinUSB_CompatID);
                    } else if (pMySetupReqPak->wIndex == 0x0005) {
                        pDescr = MyWinUSB_Properties;
                        len = sizeof(MyWinUSB_Properties);
                    } else {
                        errflag = 0xFF;
                    }
                    break;
                case MS_OS_20_VENDOR_CODE: /* MS OS 2.0 Descriptor Set (wIndex=0x0007) */
                    if (pMySetupReqPak->wIndex == 0x0007) {
                        pDescr = MyMSOS20_DescSet;
                        len = sizeof(MyMSOS20_DescSet);
                    } else {
                        errflag = 0xFF;
                    }
                    break;
                default:
                    errflag = 0xFF; /* operation failed */
                    break;
                }
            } else if ((pMySetupReqPak->bRequestType & USB_REQ_TYP_MASK) == USB_REQ_TYP_CLASS) {
                /* CDC class request */
                switch (USBHS_Dev_SetupReqCode) {
                case 0x20:  /* SET_LINE_CODING - ignore */
                    len = 0;
                    break;
                case 0x21:  /* GET_LINE_CODING - return 115200-8-N-1 */
                    Ep0Buffer[0] = 0x00; Ep0Buffer[1] = 0xC2; Ep0Buffer[2] = 0x01; Ep0Buffer[3] = 0x00;
                    Ep0Buffer[4] = 0x00; Ep0Buffer[5] = 0x00; Ep0Buffer[6] = 0x08;
                    pDescr = Ep0Buffer;
                    len = 7;
                    break;
                case 0x22:  /* SET_CONTROL_LINE_STATE - ACK */
                    len = 0;
                    break;
                case 0x23:  /* CDC_SEND_BREAK - ACK */
                    len = 0;
                    break;
                default:
                    errflag = 0xFF;
                    break;
                }
            }

            /* Determine whether it can be processed normally */
            if (errflag != 0xFF) {
                if (USBHS_Dev_SetupReqLen > len) {
                    USBHS_Dev_SetupReqLen = len;
                }
                len = (USBHS_Dev_SetupReqLen >= USBHS_UEP0_SIZE) ?
                        USBHS_UEP0_SIZE : USBHS_Dev_SetupReqLen;
                if (pDescr != NULL && len > 0u) {
                    memcpy(Ep0Buffer, pDescr, len);
                    pDescr += len;
                }
            }
        } else {
            /* Handles standard USB request packets */
            switch (USBHS_Dev_SetupReqCode) {
            case USB_GET_DESCRIPTOR: {
                switch ((( pMySetupReqPak->wValue) >> 8)) {
                case USB_DESCR_TYP_DEVICE:
                    /* Get device descriptor */
                    pDescr = MyDevDescr;
                    len = MyDevDescr[0];
                    break;

                case USB_DESCR_TYP_CONFIG:
                    /* 按实测协商速率返回 512B(HS) 或 64B(FS) 配置描述符 */
                    USBHS_Dev_Speed = ((USBHSD->SPEED_TYPE & 0x03u) == 0x01u) ? 0x01u : 0x00u;
                    if (((pMySetupReqPak->wValue) & 0xff) == 0x01) {
                        if (USBHS_Dev_Speed == 0x01u) {
                            pDescr = MyCfgDescr_HS;
                            len = MyCfgDescr_HS[2];
                        } else {
                            pDescr = MyCfgDescr_FS;
                            len = MyCfgDescr_FS[2];
                        }
                    } else if (USBHS_Dev_Speed == 0x01u) {
                        pDescr = MyCfgDescr_Vendor_HS;
                        len = MyCfgDescr_Vendor_HS[2];
                    } else {
                        pDescr = MyCfgDescr_Vendor;
                        len = MyCfgDescr_Vendor[2];
                    }
                    break;

                case USB_DESCR_TYP_STRING:
                    /* Get string descriptor */
                    switch (( pMySetupReqPak->wValue) & 0xff) {
                    case 0:
                        /* Language string descriptor */
                        pDescr = MyLangDescr;
                        len = MyLangDescr[0];
                        break;

                    case 1:
                        /* USB vendor string descriptor */
                        pDescr = MyManuInfo;
                        len = sizeof(MyManuInfo);
                        break;

                    case 2:
                        /* USB product string descriptor */
                        pDescr = MyProdInfo;
                        len = sizeof(MyProdInfo);
                        break;

                    case 3:
                        /* USB serial number string descriptor */
                        pDescr = MySerNumInfo;
                        len = sizeof(MySerNumInfo);
                        break;

                    case 4:
                        /* Interface string: "WCH CMSIS-DAP" */
                        pDescr = MyIfcInfo;
                        len = sizeof(MyIfcInfo);
                        break;

                    case 5:
                        /* Interface string: "WCH-LinkE RV-DAP" */
                        pDescr = MyIfcRVInfo;
                        len = sizeof(MyIfcRVInfo);
                        break;

                    case 6:
                        /* Interface string: "WCH-LinkE CDC" */
                        pDescr = MyIfcCDCInfo;
                        len = sizeof(MyIfcCDCInfo);
                        break;

                    case 0xEE:
                        /* WCID OS String Descriptor */
                        pDescr = MyOSStringDesc;
                        len = MyOSStringDesc[0];
                        break;

                    default:
                        errflag = 0xFF;
                        break;
                    }
                    break;

                case 6:
                    pDescr = (PUINT8) &MyUSBQUADesc[0];
                    len = sizeof(MyUSBQUADesc);
                    break;

                case 7:
                    /* Other speed configuration descriptors */
                    if (USBHS_Dev_Speed == 0x01)
                        errflag = 0xFF;
                    break;

                case 0x0f:
                    /* BOS descriptor (USB 2.01, MS OS 2.0 Platform Capability) */
                    pDescr = MyBOSDesc;
                    len = sizeof(MyBOSDesc);
                    break;
                default:
                    errflag = 0xFF;
                    break;
                }

                /* Determine whether it can be processed normally */
                if (errflag != 0xFF) {
                    if (USBHS_Dev_SetupReqLen > len) {
                        USBHS_Dev_SetupReqLen = len;
                    }
                    len = (USBHS_Dev_SetupReqLen >= USBHS_UEP0_SIZE) ?
                            USBHS_UEP0_SIZE : USBHS_Dev_SetupReqLen;
                    if (pDescr != NULL && len > 0u) {
                        memcpy(Ep0Buffer, pDescr, len);
                        pDescr += len;
                    }
                }
            }
                break;

            case USB_SET_ADDRESS:
                /* Set address */
                USBHS_Dev_Address = ( pMySetupReqPak->wValue) & 0xff;
                break;

            case USB_GET_CONFIGURATION:
                /* Get configuration value */
                Ep0Buffer[0] = USBHS_Dev_Config;
                if (USBHS_Dev_SetupReqLen > 1) {
                    USBHS_Dev_SetupReqLen = 1;
                }
                break;

            case USB_SET_CONFIGURATION:
                /* Set configuration values + reset endpoint data toggles (USB 2.0 §9.4.7) */
                USBHS_Dev_Config = ( pMySetupReqPak->wValue) & 0xff;
                USBHS_Dev_EnumStatus = 0x01;
                USBHSD->UEP1_TX_LEN = 0;
                USBHSD->UEP1_TX_CTRL = USBHS_EP_T_RES_NAK | USBHS_EP_T_TOG_0;
                USBHSD->UEP1_RX_CTRL = USBHS_EP_R_RES_ACK | USBHS_EP_R_TOG_0;
                USBHSD->UEP2_TX_LEN = 0;
                USBHSD->UEP2_TX_CTRL = USBHS_EP_T_RES_NAK | USBHS_EP_T_TOG_0;
                USBHSD->UEP2_RX_CTRL = USBHS_EP_R_RES_ACK | USBHS_EP_R_TOG_0;
                USBHSD->UEP3_TX_LEN = 0;
                USBHSD->UEP3_TX_CTRL = USBHS_EP_T_RES_NAK | USBHS_EP_T_TOG_0;
                USBHSD->UEP3_RX_CTRL = USBHS_EP_R_RES_ACK | USBHS_EP_R_TOG_0;
                EP1_OUT_Flag = 0;
                EP2_OUT_Flag = 0;
                break;

            case USB_CLEAR_FEATURE: {
                /* Clear properties */
                if (( pMySetupReqPak->bRequestType & USB_REQ_RECIP_MASK)
                        == USB_REQ_RECIP_ENDP) {
                    /* clear endpoint */
                    switch (( pMySetupReqPak->wIndex) & 0xff)/* wIndexL */
                    {
                    case 0x82:
                        /* SET Endp2 Tx to USBHS_EP_T_RES_NAK;USBHS_EP_T_TOG_0;len = 0 */
                        USBHSD->UEP2_TX_LEN = 0;
                        USBHSD->UEP2_TX_CTRL = USBHS_EP_T_RES_NAK
                                | USBHS_EP_T_TOG_0;
                        break;

                    case 0x02:
                        /* SET Endp2 Rx to USBHS_EP_R_RES_ACK;USBHS_EP_R_TOG_0 */
                        USBHSD->UEP2_RX_CTRL = USBHS_EP_R_RES_ACK
                                | USBHS_EP_R_TOG_0;
                        break;

                    case 0x81:
                        /* SET Endp1 Tx to USBHS_EP_T_RES_NAK;USBHS_EP_T_TOG_0;len = 0 */
                        USBHSD->UEP1_TX_LEN = 0;
                        USBHSD->UEP1_TX_CTRL = USBHS_EP_T_RES_NAK
                                | USBHS_EP_T_TOG_0;
                        break;

                    case 0x01:
                        /* SET Endp1 Rx to USBHS_EP_R_RES_ACK;USBHS_EP_R_TOG_0 */
                        USBHSD->UEP1_RX_CTRL = USBHS_EP_R_RES_ACK
                                | USBHS_EP_R_TOG_0;
                        break;

                    default:
                        errflag = 0xFF;
                        break;
                    }
                }

                else {
                    errflag = 0xFF;

                }
                break;
                case USB_SET_FEATURE:
                if (( pMySetupReqPak->bRequestType & 0x1F) == 0x00) {
                    if ( pMySetupReqPak->wValue == 0x01) {
                        errflag = 0xFF;

                    } else {
                        errflag = 0xFF;
                    }
                } else if (( pMySetupReqPak->bRequestType & 0x1F) == 0x02) {
                    if ( pMySetupReqPak->wValue == 0x00) {
                        switch (( pMySetupReqPak->wIndex) & 0xff) {
                        case 0x82:
                            USBHSD->UEP2_TX_CTRL = ( USBHSD->UEP2_TX_CTRL
                                    & ~USBHS_EP_T_RES_MASK)
                                    | USBHS_EP_T_RES_STALL;
                            break;

                        case 0x02:
                            USBHSD->UEP2_RX_CTRL = ( USBHSD->UEP2_RX_CTRL
                                    & ~USBHS_EP_R_RES_MASK)
                                    | USBHS_EP_R_RES_STALL;
                            break;

                        case 0x81:
                            USBHSD->UEP1_TX_CTRL = ( USBHSD->UEP1_TX_CTRL
                                    & ~USBHS_EP_T_RES_MASK)
                                    | USBHS_EP_T_RES_STALL;
                            break;

                        case 0x01:
                            USBHSD->UEP1_RX_CTRL = ( USBHSD->UEP1_RX_CTRL
                                    & ~USBHS_EP_R_RES_MASK)
                                    | USBHS_EP_R_RES_STALL;
                            break;

                        default:
                            errflag = 0xFF;
                            break;
                        }
                    } else {
                        errflag = 0xFF;
                    }
                } else {
                    errflag = 0xFF;
                }
                break;
            }

            case USB_GET_INTERFACE:
                Ep0Buffer[0] = 0x00;
                if (USBHS_Dev_SetupReqLen > 1) {
                    USBHS_Dev_SetupReqLen = 1;
                }
                break;

            case USB_SET_INTERFACE:
                Ep0Buffer[0] = 0x00;
                if (USBHS_Dev_SetupReqLen > 1) {
                    USBHS_Dev_SetupReqLen = 1;
                }
                break;

            case USB_GET_STATUS:
                Ep0Buffer[0] = 0x00;
                Ep0Buffer[1] = 0x00;
                if ( pMySetupReqPak->wIndex == 0x81) {
                    if (( USBHSD->UEP1_TX_CTRL & USBHS_EP_T_RES_MASK)
                            == USBHS_EP_T_RES_STALL) {
                        Ep0Buffer[0] = 0x01;
                    }
                } else if ( pMySetupReqPak->wIndex == 0x01) {
                    if (( USBHSD->UEP1_RX_CTRL & USBHS_EP_R_RES_MASK)
                            == USBHS_EP_R_RES_STALL) {
                        Ep0Buffer[0] = 0x01;
                    }
                } else if ( pMySetupReqPak->wIndex == 0x82) {
                    if (( USBHSD->UEP2_TX_CTRL & USBHS_EP_T_RES_MASK)
                            == USBHS_EP_T_RES_STALL) {
                        Ep0Buffer[0] = 0x01;
                    }
                } else if ( pMySetupReqPak->wIndex == 0x02) {
                    if (( USBHSD->UEP2_RX_CTRL & USBHS_EP_R_RES_MASK)
                            == USBHS_EP_R_RES_STALL) {
                        Ep0Buffer[0] = 0x01;
                    }
                }
                if (USBHS_Dev_SetupReqLen > 2) {
                    USBHS_Dev_SetupReqLen = 2;
                }
                break;

            default:
                errflag = 0xff;
                break;
            }
        }

        if (errflag == 0xFF) {
            /* IN - STALL / OUT - DATA - STALL */
            USBHS_Dev_SetupReqCode = 0xFF;
            USBHSD->UEP0_TX_LEN = 0;
            USBHSD->UEP0_TX_CTRL = USBHS_EP_T_RES_STALL;
            USBHSD->UEP0_RX_CTRL = USBHS_EP_R_RES_STALL;
        } else {
            /* DATA stage (IN -DATA1-ACK) */
            if (chtype & 0x80) {
                len = (USBHS_Dev_SetupReqLen > USBHS_UEP0_SIZE) ?
                        USBHS_UEP0_SIZE : USBHS_Dev_SetupReqLen;
                USBHS_Dev_SetupReqLen -= len;
            } else {
                len = 0;
            }
            USBHSD->UEP0_TX_LEN = len;
            USBHSD->UEP0_TX_CTRL = USBHS_EP_T_RES_ACK | USBHS_EP_T_TOG_1;
        }
        USBHSD->INT_FG = USBHS_SETUP_FLAG;
    } else if (USBHS_Int_Flag & USBHS_DETECT_FLAG) {
        /* USB Bus Reset: 复位所有状态与等待/忙标志, 防止主循环死等 */
        USBHS_Dev_Config = 0x00;
        USBHS_Dev_Address = 0x00;
        USBHS_Dev_SleepStatus = 0x00;
        USBHS_Dev_EnumStatus = 0x00;
        USBHS_Dev_SetupReqLen = 0x00;
        USBHS_Dev_Speed = ((USBHSD->SPEED_TYPE & 0x03u) == 0x01u) ? 0x01u : 0x00u;
        pDescr = NULL;
        EP1_OUT_Flag = 0;
        EP2_OUT_Flag = 0;
        EP1_Rx_Cnt = 0;
        EP2_Rx_Cnt = 0;
        EP3_Rx_Cnt = 0;
        EP1_RX_Consuming = 0;
        EP2_RX_Consuming = 0;
        USBHS_Bus_Reset_Flag = 1;
        USBHS_Device_Endp_Init();
        USBHS_Device_SetAddress(USBHS_Dev_Address);
        USBHSD->INT_FG = USBHS_DETECT_FLAG;
    } else if (USBHS_Int_Flag & USBHS_SUSPEND_FLAG) {
        /* USB Suspend: 遵循 USB 2.0 §9.1.1.5 保留各端点 DATA0/DATA1 toggle，
         * 仅清理挂起中的 TX 并对既无待处理包也未被主循环消费的空闲 RX 端点维持 ACK */
        USBHS_Dev_SleepStatus &= ~0x02;
        USBHS_Dev_EnumStatus = 0x01;
        USBHSD->UEP1_TX_CTRL = (USBHSD->UEP1_TX_CTRL & ~USBHS_EP_T_RES_MASK) | USBHS_EP_T_RES_NAK;
        if (!EP1_OUT_Flag && !EP1_RX_Consuming) {
            USBHSD->UEP1_RX_CTRL = (USBHSD->UEP1_RX_CTRL & ~USBHS_EP_R_RES_MASK) | USBHS_EP_R_RES_ACK;
        }
        USBHSD->UEP2_TX_CTRL = (USBHSD->UEP2_TX_CTRL & ~USBHS_EP_T_RES_MASK) | USBHS_EP_T_RES_NAK;
        if (!EP2_OUT_Flag && !EP2_RX_Consuming) {
            USBHSD->UEP2_RX_CTRL = (USBHSD->UEP2_RX_CTRL & ~USBHS_EP_R_RES_MASK) | USBHS_EP_R_RES_ACK;
        }
        USBHSD->UEP3_TX_CTRL = (USBHSD->UEP3_TX_CTRL & ~USBHS_EP_T_RES_MASK) | USBHS_EP_T_RES_NAK;
        USBHSD->UEP3_RX_CTRL = (USBHSD->UEP3_RX_CTRL & ~USBHS_EP_R_RES_MASK) | USBHS_EP_R_RES_ACK;
        USBHSD->INT_FG = USBHS_SUSPEND_FLAG;
    }
}

uint16_t usbhs_bulk_mps(void)
{
    return (USBHS_Dev_Speed == 0x01u) ? 512u : 64u;
}

void DevEPhs_IN_Deal(UINT16 l) {
    USBHSD->UEP2_TX_LEN = l;
    USBHSD->UEP2_TX_CTRL = (USBHSD->UEP2_TX_CTRL & (~USBHS_EP_T_RES_MASK))
            | USBHS_EP_T_RES_ACK;
}

void DevEPhs_OUT_Deal(UINT16 l) {
    /* 数据留在 Ep2Buffer, 由主循环分发 (0x81->EP1 vendor, 其余->DAP)。
     * 不得在此自发应答: 旧版在此回 2 字节 00 00 会污染 DAP 应答流
     * (2026-09-06 自查 B15 修复)。 */
    (void)l;
}

/* ================================================================
 * usb_transport.h 后端实现 (WCH USBHS)
 * ================================================================ */

void usb_transport_init(void)
{
    s_usb_irq_lock_depth = 0uL;
    USBHS_RCC_Init();
    USBHS_Device_Init(ENABLE);
    NVIC_EnableIRQ(USBHS_IRQn);
}

void usb_transport_irq_lock(void)
{
    NVIC_DisableIRQ(USBHS_IRQn);
    s_usb_irq_lock_depth++;
    __asm__ volatile("" ::: "memory");
}

void usb_transport_irq_unlock(void)
{
    __asm__ volatile("" ::: "memory");
    if (s_usb_irq_lock_depth > 0uL) {
        s_usb_irq_lock_depth--;
        if (s_usb_irq_lock_depth == 0uL) {
            NVIC_EnableIRQ(USBHS_IRQn);
        }
    }
}

uint16_t usb_transport_bulk_mps(void)
{
    return usbhs_bulk_mps();
}

uint8_t usb_transport_ep_tx_ready(uint8_t ep)
{
    switch (ep) {
    case 1u: return ((USBHSD->UEP1_TX_CTRL & USBHS_EP_T_RES_MASK) != USBHS_EP_T_RES_ACK) ? 1u : 0u;
    case 2u: return ((USBHSD->UEP2_TX_CTRL & USBHS_EP_T_RES_MASK) != USBHS_EP_T_RES_ACK) ? 1u : 0u;
    case 3u: return ((USBHSD->UEP3_TX_CTRL & USBHS_EP_T_RES_MASK) != USBHS_EP_T_RES_ACK) ? 1u : 0u;
    default: return 0u;
    }
}

void usb_transport_ep_send(uint8_t ep, const uint8_t *data, uint16_t len)
{
    if (len > USBHS_MAX_PACK_SIZE) len = USBHS_MAX_PACK_SIZE;
    switch (ep) {
    case 1u:
        if (len > 0u) memcpy(&Ep1Buffer[USBHS_MAX_PACK_SIZE], data, len);
        USBHSD->UEP1_TX_LEN  = len;
        USBHSD->UEP1_TX_CTRL = (USBHSD->UEP1_TX_CTRL & ~USBHS_EP_T_RES_MASK) | USBHS_EP_T_RES_ACK;
        break;
    case 2u:
        if (len > 0u) memcpy(&Ep2Buffer[USBHS_MAX_PACK_SIZE], data, len);
        USBHSD->UEP2_TX_LEN  = len;
        USBHSD->UEP2_TX_CTRL = (USBHSD->UEP2_TX_CTRL & ~USBHS_EP_T_RES_MASK) | USBHS_EP_T_RES_ACK;
        break;
    case 3u:
        if (len > 0u) memcpy(&Ep3Buffer[USBHS_MAX_PACK_SIZE], data, len);
        USBHSD->UEP3_TX_LEN  = len;
        USBHSD->UEP3_TX_CTRL = (USBHSD->UEP3_TX_CTRL & ~USBHS_EP_T_RES_MASK) | USBHS_EP_T_RES_ACK;
        break;
    default:
        break;
    }
}

void usb_transport_ep_rx_rearm(uint8_t ep)
{
    usb_transport_irq_lock();
    switch (ep) {
    case 1u:
        EP1_RX_Consuming = 0u;
        USBHSD->UEP1_RX_CTRL = (USBHSD->UEP1_RX_CTRL & ~USBHS_EP_R_RES_MASK) | USBHS_EP_R_RES_ACK;
        break;
    case 2u:
        EP2_RX_Consuming = 0u;
        USBHSD->UEP2_RX_CTRL = (USBHSD->UEP2_RX_CTRL & ~USBHS_EP_R_RES_MASK) | USBHS_EP_R_RES_ACK;
        break;
    default:
        break;
    }
    usb_transport_irq_unlock();
}

uint8_t *usb_transport_ep_rx_buf(uint8_t ep)
{
    switch (ep) {
    case 1u: return Ep1Buffer;
    case 2u: return Ep2Buffer;
    case 3u: return Ep3Buffer;
    default: return NULL;
    }
}

void usb_transport_poll_events(usb_rx_events_t *ev)
{
    ev->bus_reset = 0u;
    ev->ep1_ready = 0u;
    ev->ep1_len   = 0u;
    ev->ep2_ready = 0u;
    ev->ep2_len   = 0u;

    usb_transport_irq_lock();
    if (USBHS_Bus_Reset_Flag) {
        USBHS_Bus_Reset_Flag = 0u;
        ev->bus_reset = 1u;
    }
    if (EP1_OUT_Flag) {
        EP1_OUT_Flag = 0u;
        EP1_RX_Consuming = 1u;
        ev->ep1_len   = EP1_Rx_Cnt;
        ev->ep1_ready = 1u;
    }
    if (EP2_OUT_Flag) {
        EP2_OUT_Flag = 0u;
        EP2_RX_Consuming = 1u;
        ev->ep2_len   = EP2_Rx_Cnt;
        ev->ep2_ready = 1u;
    }
    usb_transport_irq_unlock();
}

uint8_t usb_transport_get_mode(void)
{
    return USB_MODE_RV_FS;
}

void usb_transport_switch_mode_and_reset(uint8_t mode)
{
    uint16_t magic = (mode == USB_MODE_DAP_HS_WINUSB) ? 0xA512u : 0xA510u;
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_PWR | RCC_APB1Periph_BKP, ENABLE);
    PWR_BackupAccessCmd(ENABLE);
    BKP_WriteBackupRegister(BKP_DR1, magic);
    (void)BKP_ReadBackupRegister(BKP_DR1);
    Delay_Ms(20);
    USBHS_Device_Init(DISABLE);
    Delay_Ms(60);
    *(volatile uint32_t *)0xE000E048 = 0xBEEF0080uL;
    for (;;) {}
}

