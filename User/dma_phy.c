/**
 * @file    dma_phy.c
 * @brief   单线物理层 — TX: TIM3_CH2 PWM + DMA1_CH3 逐槽改写 ATRLR
 *                    RX: GPIO 开漏读槽 bit-bang + TIM4 拍计时/超时
 *
 * 槽字母表 (官方 flash 0x1CA84 表, 1 拍 = 1.125us):
 *   1 位 = ARR4 (5.6us)   0 位 = ARR9 (11.25us)
 *   同步 = ARR2   读头 = ARR48 (~55us)   间隙 = ARR0
 * 帧型:
 *   写 45 槽 (DMA 0x2D): [2][2] + addr7(MSB) + [9] + data32 + [9][9][2]
 *   读 12 槽 (DMA 0x0C): [48][0] + addr7 + [4][9][9], 目标随后驱 32bit
 * 地址段 7 位无 RW、无校验位、无线上 ACK (与两线截然不同)。
 *
 * 盲区 (规格书 §7): PWM 高低段极性未定 → CCR2 取中点占空; 读头识别容差未定。
 */

#include "dma_phy.h"
#include <string.h>
#include "ch32v30x_usbhs_device.h"
#include "wire_phy.h"

/* PA7 模式: AF 推挽 0b1011 (TX), GPIO 开漏 0b0111 (RX: ODR 控制驱低/释放) */
#define PA7_AF_PP       0xBuL
#define PA7_OD_GPIO     0x7uL

#define SLOT_MAX        48u
static uint16_t slot_table[SLOT_MAX];

#define RX_TIMEOUT_TICKS 20000uL    /* ~22.5ms, 对齐官方 TIM3 超时量级 */

/* ---- PA7 模式切换 (CFGLR bits[31:28]) ---- */

static void pa7_mode(uint32_t cfg)
{
    GPIOA_CFGLR_REG = (GPIOA_CFGLR_REG & ~SWDIO_CFGLR_MASK) | (cfg << SWDIO_CFGLR_SHIFT);
}

/* ---- 定时器/DMA 初始化 ---- */

int sdio_init(void)
{
    TIM_TimeBaseInitTypeDef tim;
    GPIO_InitTypeDef g;

    RCC_APB1PeriphClockCmd(SDIO_PWM_RCC | SDIO_RX_RCC, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    /* PA7 → AF 推挽 (TIM3_CH2 默认映射) */
    g.GPIO_Pin = SWDIO_PIN; g.GPIO_Mode = GPIO_Mode_AF_PP; g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &g);
    pa7_mode(PA7_AF_PP);

    /* TIM3: PWM 时基, 1 拍 = 1.125us */
    tim.TIM_Prescaler     = (uint16_t)SDIO_SLOT_PSC;
    tim.TIM_Period        = SDIO_ARR_BIT1;
    tim.TIM_CounterMode   = TIM_CounterMode_Up;
    tim.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(SDIO_PWM_TIM, &tim);

    /* CH2: PWM mode 1 + 预装载 (OC2M=110, OC2PE); 极性盲区→中点占空 */
    SDIO_PWM_TIM->CHCTLR1 = (0x6uL << 12) | (0x1uL << 11);
    SDIO_PWM_TIM->CH2CVR  = (SDIO_ARR_BIT1 + 1uL) / 2uL;
    SDIO_PWM_TIM->CCER   |= (0x1uL << 4);            /* CC2E */
    SDIO_PWM_TIM->DMAINTENR |= (0x1uL << 8);         /* UDE: update 触发 DMA */
    SDIO_PWM_TIM->CNT = 0;
    SDIO_PWM_TIM->CTLR1 &= ~TIM_CEN;           /* 先不发 */

    /* TIM4: RX 读槽拍计时, 自由计数 */
    tim.TIM_Prescaler = (uint16_t)SDIO_SLOT_PSC;
    tim.TIM_Period    = 0xFFFF;
    TIM_TimeBaseInit(SDIO_RX_TIM, &tim);
    TIM_Cmd(SDIO_RX_TIM, ENABLE);

    return 0;
}

/* ---- TX: 组槽帧 + DMA 发送 ---- */

static int build_write_frame(uint8_t addr, uint32_t data)
{
    int idx = 0, i;

    slot_table[idx++] = SDIO_ARR_SYNC;
    slot_table[idx++] = SDIO_ARR_SYNC;
    for (i = 6; i >= 0; i--)                         /* 7 位地址, MSB 先, 无 RW */
        slot_table[idx++] = ((addr >> i) & 1u) ? SDIO_ARR_BIT1 : SDIO_ARR_BIT0;
    slot_table[idx++] = SDIO_ARR_GAP;                /* [9] 分隔 */
    for (i = 31; i >= 0; i--)
        slot_table[idx++] = ((data >> i) & 1u) ? SDIO_ARR_BIT1 : SDIO_ARR_BIT0;
    slot_table[idx++] = SDIO_ARR_GAP;
    slot_table[idx++] = SDIO_ARR_GAP;
    slot_table[idx++] = SDIO_ARR_SYNC;               /* [9][9][2] 收尾 */
    return idx;                                      /* 45 */
}

static int build_read_frame(uint8_t addr)
{
    int idx = 0, i;

    slot_table[idx++] = SDIO_ARR_READ_HEAD;          /* [48] 读头 ~55us */
    slot_table[idx++] = SDIO_ARR_GAP;                /* [0] */
    for (i = 6; i >= 0; i--)
        slot_table[idx++] = ((addr >> i) & 1u) ? SDIO_ARR_BIT1 : SDIO_ARR_BIT0;
    slot_table[idx++] = SDIO_ARR_BIT1;               /* [4] */
    slot_table[idx++] = SDIO_ARR_GAP;                /* [9] */
    slot_table[idx++] = SDIO_ARR_GAP;                /* [9] */
    return idx;                                      /* 12 */
}

static void sdio_dma_send(int count)
{
    DMA_InitTypeDef dma;
    uint32_t guard = 4000000uL;

    /* 官方 sub_341A: DMA 期间屏蔽 USB 中断 */
    USBHSD->INT_EN = 0;

    SDIO_PWM_TIM->CNT = 0;

    DMA_DeInit(SDIO_PWM_DMA_CH);
    dma.DMA_PeripheralBaseAddr = (uint32_t)&SDIO_PWM_TIM->ATRLR;
    dma.DMA_MemoryBaseAddr     = (uint32_t)slot_table;
    dma.DMA_DIR                = DMA_DIR_PeripheralDST;
    dma.DMA_BufferSize         = (uint32_t)count;
    dma.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    dma.DMA_MemoryDataSize     = DMA_MemoryDataSize_HalfWord;
    dma.DMA_Mode               = DMA_Mode_Normal;
    dma.DMA_Priority           = DMA_Priority_VeryHigh;
    dma.DMA_M2M                = DMA_M2M_Disable;
    DMA_Init(SDIO_PWM_DMA_CH, &dma);
    DMA_Cmd(SDIO_PWM_DMA_CH, ENABLE);

    SDIO_PWM_TIM->CTLR1 |= TIM_CEN;            /* 起振, update 流驱动 DMA */

    while (DMA_GetFlagStatus(SDIO_PWM_DMA_FLAG) == RESET) {
        if (--guard == 0uL) break;
    }
    DMA_ClearFlag(SDIO_PWM_DMA_FLAG);

    /* 等最后一段槽发完 (当前 ARR 周期) */
    Delay_Us(60);
    SDIO_PWM_TIM->CTLR1 &= ~TIM_CEN;
    DMA_Cmd(SDIO_PWM_DMA_CH, DISABLE);

    USBHSD->INT_EN = 0x27;                           /* 官方恢复值 */
}

/* ---- RX: 1-Wire 式读槽 ×32 (官方 sub_341A post-DMA 逐拍复刻) ---- */

static uint32_t sdio_read_response(void)
{
    uint32_t result = 0;
    int i;

    pa7_mode(PA7_OD_GPIO);                           /* GPIO 开漏 */
    GPIOA->BSHR = SWDIO_BSHR_SET;                    /* ODR=1: 释放态 */
    GPIOA_CFGLR_REG = (GPIOA_CFGLR_REG & ~PULLUP_CFGLR_MASK) | PULLUP_OUT_PP;
    GPIOA->BSHR = PULLUP_BSHR_SET;                   /* PA6 高: 经 1K 补强上拉 */

    for (i = 31; i >= 0; i--) {
        uint32_t guard;
        int bit;

        GPIOA->BCR = SWDIO_BSHR_SET;                 /* 起始: 驱低 ~2 拍 */
        SDIO_RX_TIM->CNT = 0;
        while (SDIO_RX_TIM->CNT <= 1uL) { }

        GPIOA->BSHR = SWDIO_BSHR_SET;                /* 释放总线 */
        SDIO_RX_TIM->CNT = 0;
        while (SDIO_RX_TIM->CNT == 0uL) { }          /* ≥1 拍后采样 */

        bit = (int)((GPIOA_INDR_REG >> SWDIO_BIT) & 1uL);
        result = (result << 1) | (uint32_t)bit;
        if (bit == 0) {                              /* 目标拉低: 等其释放, TIM4 计拍超时 */
            SDIO_RX_TIM->CNT = 0;
            guard = RX_TIMEOUT_TICKS;
            while (!(GPIOA_INDR_REG & SWDIO_BSHR_SET)) {
                if ((SDIO_RX_TIM->CNT > guard) || (--guard == 0uL)) break;
            }
        }
        SDIO_RX_TIM->CNT = 0;                        /* 帧间隔 ~2 拍 */
        while (SDIO_RX_TIM->CNT <= 1uL) { }
    }

    /* 换向稳定: 35 拍, 恢复 AF 推挽 */
    SDIO_RX_TIM->CNT = 0;
    while (SDIO_RX_TIM->CNT < 35uL) { }
    pa7_mode(PA7_AF_PP);
    GPIOA_CFGLR_REG = (GPIOA_CFGLR_REG & ~PULLUP_CFGLR_MASK) | PULLUP_IN_FLOAT;

    return result;
}

/* ---- 对外 ---- */

int sdio_xfer_write(uint8_t addr, uint32_t data)
{
    int n = build_write_frame(addr, data);
    pa7_mode(PA7_AF_PP);
    sdio_dma_send(n);
    /* 释放: TIM3 停止后 AF 引脚电平不定, 切 GPIO 开漏驱高作空闲
     * (对应官方"发完 PA9 输出高恢复空闲") */
    pa7_mode(PA7_OD_GPIO);
    GPIOA->BSHR = SWDIO_BSHR_SET;
    return 0;                                        /* 无线上 ACK */
}

int sdio_xfer_read(uint8_t addr, uint32_t *data)
{
    int n = build_read_frame(addr);
    pa7_mode(PA7_AF_PP);
    sdio_dma_send(n);
    if (data) *data = sdio_read_response();
    return 0;
}

/* 单线激活 (官方 0x8014D7A): 魔数 0x5AA50400→0x7E/0x7D (注意与两线的 ...0401 不同),
 * 读 0x7D 校验高 16 位==0x5AA5, 失败重试 60 次 (backoff 0..29500 步长 500) */

#define SDIO_MAGIC1_ADDR  0x7Eu
#define SDIO_MAGIC1_VAL   0x5AA50400uL
#define SDIO_MAGIC2_ADDR  0x7Du
#define SDIO_MAGIC2_VAL   0x5AA50400uL
#define SDIO_BACKOFF_MS_MAX 29500u
#define SDIO_BACKOFF_STEP 500u

int sdio_activate(void)
{
    int attempt;
    uint16_t backoff_ms = 0;
    uint32_t v;

    sdio_init();
    GPIOA_CFGLR_REG = (GPIOA_CFGLR_REG & ~PULLUP_CFGLR_MASK) | PULLUP_OUT_PP;
    GPIOA->BSHR = PULLUP_BSHR_SET;                   /* 激活期 PA6 推挽高 (对应官方 PC6 两阶段) */

    for (attempt = 0; attempt < (int)LINK_ATTACH_RETRIES; attempt++) {
        (void)sdio_xfer_write(SDIO_MAGIC1_ADDR, SDIO_MAGIC1_VAL);
        (void)sdio_xfer_write(SDIO_MAGIC2_ADDR, SDIO_MAGIC2_VAL);
        (void)sdio_xfer_read(SDIO_MAGIC2_ADDR, &v);
        if ((v & 0xFFFF0000uL) == LINK_READBACK_MAGIC) {
            return 0;
        }
        Delay_Ms(backoff_ms);
        if (backoff_ms < SDIO_BACKOFF_MS_MAX) backoff_ms += SDIO_BACKOFF_STEP;
    }
    return -1;
}
