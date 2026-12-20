/**
 * @file    config.h
 * @brief   WCH-Link compatible debugger — pin / timer / protocol definitions
 *
 * MCU:    CH32V307VCT6, HSE 96MHz (SYSCLK_FREQ_96MHz_HSE)
 * Board:  自研板, 调试口与硬件 SPI1 引脚兼容 (SCK/MOSI/MISO)
 *
 * Pins (user design; original LinkE uses PA13/PA14):
 *   PA5 = SCLK  (SPI1_SCK)   两线时钟, host 永远驱动
 *   PA7 = SDIO  (SPI1_MOSI)  两线数据, 半双工; 单线模式复用 (TIM3_CH2 默认映射)
 *   PA6 = PULLUP(SPI1_MISO)  经 1K 接 PA7, RX/turnaround 期间驱高作弱上拉
 *   RST 引脚见 RST_* 宏 (原版 PC8, 按底板实际调整)
 *
 * 协议依据: kimi_workspace\fw_wire\线协议规格书.md (07-25 勘误后版)
 *          kimi_workspace\fw_wire_1w\单线协议规格书.md
 * EP1 命令依据: kimi_workspace\fw_cmd\命令映射表.md
 */

#ifndef __CONFIG_H__
#define __CONFIG_H__

#include "ch32v30x.h"

/* ================================================================
 * Debugger Clock Source Selection (144 MHz SYSCLK + USBHS PHY)
 *   0 = HSE 优先，起振超时自动回退内部 HSI-PLL 144MHz (默认，兼顾 USBHS 精度与无晶振容错)
 *   1 = 仅外部 8MHz HSE 晶振 (不回退)
 *   2 = 仅内部 HSI-PLL 144MHz (无晶振板快速启动)
 * ================================================================ */
#ifndef DEBUGGER_CLK_MODE
#define DEBUGGER_CLK_MODE       0u
#endif

extern volatile uint8_t g_sysclk_using_hse;

/* ================================================================
 * GPIO Definitions (SPI-compatible debug header)
 * ================================================================ */

/* 数据线 PA5 (当前实测台架接线 PA5->PA13/SWDIO, PA7->PA14/SWCLK; 后续单线 TIM3_CH2 需切回 PA7=SDIO):
 * CFGLR bits[23:20] */
#define SWDIO_PORT              GPIOA
#define SWDIO_PIN               GPIO_Pin_5
#define SWDIO_BIT               5u
#define SWDIO_BSHR_SET          (1uL << SWDIO_BIT)
/* CFGLR pin 字段值: 0b0011 推挽输出 50MHz; 0b1000 上/下拉输入 (ODR 选方向) */
#define SWDIO_CFGLR_SHIFT       (SWDIO_BIT * 4u)
#define SWDIO_CFGLR_MASK        (0xFuL << SWDIO_CFGLR_SHIFT)
#define SWDIO_OUT_PP            (0x3uL << SWDIO_CFGLR_SHIFT)
#define SWDIO_IN_PUPD           (0x8uL << SWDIO_CFGLR_SHIFT)

/* 时钟线 PA7: CFGLR bits[31:28] */
#define SWCLK_PORT              GPIOA
#define SWCLK_PIN               GPIO_Pin_7
#define SWCLK_BIT               7u
#define SWCLK_BSHR_SET          (1uL << SWCLK_BIT)
#define SWCLK_CFGLR_SHIFT       (SWCLK_BIT * 4u)
#define SWCLK_CFGLR_MASK        (0xFuL << SWCLK_CFGLR_SHIFT)
#define SWCLK_OUT_PP            (0x3uL << SWCLK_CFGLR_SHIFT)

/* 弱上拉辅助 PA6 (MISO-1K-MOSI): CFGLR bits[27:24] */
#define PULLUP_PORT             GPIOA
#define PULLUP_PIN              GPIO_Pin_6
#define PULLUP_BIT              6u
#define PULLUP_BSHR_SET         (1uL << PULLUP_BIT)
#define PULLUP_CFGLR_SHIFT      (PULLUP_BIT * 4u)
#define PULLUP_CFGLR_MASK       (0xFuL << PULLUP_CFGLR_SHIFT)
#define PULLUP_OUT_PP           (0x3uL << PULLUP_CFGLR_SHIFT)
#define PULLUP_IN_FLOAT         (0x4uL << PULLUP_CFGLR_SHIFT)

/* RST 输出脚: 原版 PC8; 自研底板按实际接线改这里 */
#define RST_PORT                GPIOC
#define RST_PIN                 GPIO_Pin_8
#define RST_BSHR_SET            (1uL << 8u)

/* GPIOA 直读寄存器 (CFGLR 因引脚 <8, 区别于原版 PA13/14 用的 CFGHR) */
#define GPIOA_CFGLR_REG         (*(volatile uint32_t *)0x40010800)
#define GPIOA_INDR_REG          (*(volatile uint32_t *)0x40010808)
#define GPIOA_BSHR_REG          (*(volatile uint32_t *)0x40010810)
#define GPIOA_BCR_REG           (*(volatile uint32_t *)0x40010814)

/* ================================================================
 * Timing — TIM2 自由计数, 1 tick = 1.125us (与官方 TIM8@16MHz 等宽)
 *   PSC = SystemCoreClock*9/8e6 - 1  (96MHz -> 107, 144MHz -> 161)
 * 半位延时档位 (对应官方 gp-0x7b0): 1=8 拍(默认,~9us) 2=4 拍 3=1 拍 0=nop
 * ================================================================ */

#define WIRE_TICK_PSC()         (((SystemCoreClock * 9UL) / 8000000UL) - 1UL)

#define WIRE_SPD_GEAR0          0u      /* nop (最快 ~1Mbps) */
#define WIRE_SPD_GEAR1          1u      /* 8 拍半位 (attach 默认) */
#define WIRE_SPD_GEAR2          2u      /* 4 拍半位 */
#define WIRE_SPD_GEAR3          3u      /* 1 拍半位 */

#define HALF_BIT_TICKS_G1       8u
#define HALF_BIT_TICKS_G2       4u
#define HALF_BIT_TICKS_G3       1u

/* 单线槽宽 (TIM3, 同 1.125us tick): 1 位=ARR4(5.6us) 0 位=ARR9(11.25us)
 * 同步=2 读头=48 间隙=0 —— 与官方 ARR 表一致, 靠 PSC 归一到同一拍宽 */
#define SDIO_SLOT_PSC           WIRE_TICK_PSC()
#define SDIO_ARR_BIT1           4u
#define SDIO_ARR_BIT0           9u
#define SDIO_ARR_SYNC           2u
#define SDIO_ARR_READ_HEAD      48u
#define SDIO_ARR_GAP            0u

/* 单线 PWM: PA7 = TIM3_CH2 (默认映射), TIM3_UP = DMA1_Channel3 */
#define SDIO_PWM_TIM            TIM3
#define SDIO_PWM_RCC            RCC_APB1Periph_TIM3
#define SDIO_PWM_DMA_CH         DMA1_Channel3
#define SDIO_PWM_DMA_FLAG       DMA1_FLAG_TC3

/* 单线 RX 读槽计时: TIM4, 同 1.125us tick */
#define SDIO_RX_TIM             TIM4
#define SDIO_RX_RCC             RCC_APB1Periph_TIM4

/* ================================================================
 * DMI Register Addresses (RISC-V Debug Spec + WCH)
 * ================================================================ */

#define DMI_DATA0               0x04
#define DMI_DATA1               0x05
#define DMI_DMCONTROL           0x10
#define DMI_DMSTATUS            0x11
#define DMI_ABSTRACTCS          0x16
#define DMI_COMMAND             0x17
#define DMI_ABSTRACTAUTO        0x18
#define DMI_PROGBUF0            0x20
#define DMI_PROGBUF1            0x21
#define DMI_PROGBUF2            0x22

#define DMI_OP_READ             0x01
#define DMI_OP_WRITE            0x02

/* 链路激活 (线协议规格书 §7 / FD与QE分析报告: 读回判据高16位==0x5AA5) */
#define LINK_MAGIC1_ADDR        0x7Eu
#define LINK_MAGIC1_VAL         0x5AA50401uL    /* 两线用 ...0401; 单线规格书为 ...0400 */
#define LINK_MAGIC2_ADDR        0x7Du
#define LINK_MAGIC2_VAL         0x5AA58403uL    /* 官方 0x3AA2: lui 0x5aa58 + addi 0x403 */
#define LINK_VARIANT_MAGIC1_VAL 0x5AA58401uL    /* DESIGN_SPEC §0.5 TODO-3: 特定族写 0x7E */
#define LINK_VARIANT_MAGIC2_VAL 0x5AA58403uL    /* DESIGN_SPEC §0.5 TODO-3: 常规族写 0x7D */
#define LINK_READBACK_ADDR      0x7Du
#define LINK_READBACK_MAGIC     0x5AA50000uL
#define LINK_ATTACH_RETRIES     60u
#define DMI_RETRY_MAX           201u    /* 官方 0x800C39E: s3=0xC8 */

/* ================================================================
 * Hardware TIM2 Timeout & Critical Section Helpers (AGENTS.md #1, #3)
 * TIM2 自由计数, 1 tick = 1.125us -> 889 ticks ~= 1.000ms
 * ================================================================ */
#define TIM2_TICKS_PER_MS       889u

typedef struct {
    uint16_t last_cnt;
    uint32_t elapsed_ticks;
    uint32_t limit_ticks;
} tim_timeout_t;

void    tim_timeout_start_ms(tim_timeout_t *t, uint32_t ms);
uint8_t tim_timeout_expired(tim_timeout_t *t);

/* Init functions (config.c) */
void wire_gpio_init(void);
void wire_timer_init(void);

/* RST 脚 (cmd 0x0B-04/05, 0x0D-13/14/15) */
void board_rst_init(void);
void board_rst_drive(uint8_t level);    /* 1=高 0=低, 2=浮空 */

#endif /* __CONFIG_H__ */
