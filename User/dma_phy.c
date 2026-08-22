/**
 * @file    dma_phy.c
 * @brief   Single-wire DMA-driven physical layer for PA7 (TIM3_CH2)
 *
 * TX: DMA1_Ch3 writes slot-frame table to TIM3->ATRLR, TIM3_CH2 PWM -> PA7
 * RX: Software bit-bang in open-drain mode (no DMA for receive)
 *
 * Reversed from sub_334E (TX setup) and sub_341A (DMA engine + RX loop).
 */

#include "dma_phy.h"
#include "wire_phy.h"

/* SDK peripheral pointers */
#define TIM3x               ((TIM_TypeDef *)TIM3_BASE)
#define TIM8x               ((TIM_TypeDef *)TIM8_BASE)
#define DMA_CH3             ((DMA_Channel_TypeDef *)DMA1_Channel3_BASE)

/* Slot frame table */
#define SLOT_BUF_SIZE       60
static uint16_t slot_table[SLOT_BUF_SIZE] __attribute__((aligned(4)));

/* Bit timing (from sub_341A: PSC=17, ARR=4 or 9) */
#define SDIO_PSC            17
#define ARR_BIT1            4
#define ARR_BIT0            9

/* GPIO direct access for PA7 bit control */
#define GPIOA_BSHR_REG      (*(volatile uint32_t *)0x40010810)
#define GPIOA_BCR_REG       (*(volatile uint32_t *)0x40010814)
#define GPIOA_INDR_REG      (*(volatile uint32_t *)0x40010808)

/* USB interrupt enable register */
#define USB_INT_EN_REG      (*(volatile uint8_t *)0x40023402)

/* ================================================================
 * PA7 mode control via CFGHR bits[31:28]
 * ================================================================ */

static void pa7_mode(uint8_t cfg)
{
    /* PA7 is pin 7: uses GPIOA_CFGLR bits [31:28] (NOT CFGHR!) */
    GPIOA->CFGLR = (GPIOA->CFGLR & ~(0xFuL << 28)) | ((uint32_t)(cfg & 0xF) << 28);
}

/* ================================================================
 * Init
 * ================================================================ */

void sdio_init(void)
{
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM8, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    /* TIM8: configure for RX bit timing (PSC=17 matching original) */
    TIM8x->PSC   = SDIO_PSC;
    TIM8x->ATRLR = 0xFFFF;      /* free-running */
    TIM8x->CNT   = 0;
    TIM8x->CTLR1 |= 0x01;       /* CEN: enable counter */

    /* TIM3: PSC=17, free-running for DMA-triggered PWM */
    TIM3x->PSC   = SDIO_PSC;
    TIM3x->ATRLR = ARR_BIT1;
    TIM3x->CNT   = 0;

    /* CH2: PWM mode 1 with preload */
    TIM3x->CHCTLR1 = (0x6 << 12) | (0x1 << 11);   /* OC2M=110, OC2PE=1 */
    TIM3x->CCER   |= (0x1 << 4);                   /* CC2E: enable CH2 output */

    /* Update DMA request enable */
    TIM3x->DMAINTENR |= (0x1 << 8);                /* UDE */
}

/* ================================================================
 * TX: Build slot frame + DMA send
 * ================================================================ */

static int build_slot_frame(uint8_t cmd, uint32_t payload)
{
    int idx = 0, i;

    /* Address byte: {(cmd[6:0]<<1)|parity} MSB first = 8 entries */
    uint8_t d = cmd & 0x7F;
    d ^= d >> 4; d ^= d >> 2; d ^= d >> 1;
    uint8_t addr = ((cmd & 0x7F) << 1) | (d & 1);

    for (i = 7; i >= 0; i--)
        slot_table[idx++] = ((addr >> i) & 1) ? ARR_BIT1 : ARR_BIT0;

    /* Payload: 32 bits MSB first */
    for (i = 31; i >= 0; i--)
        slot_table[idx++] = ((payload >> i) & 1) ? ARR_BIT1 : ARR_BIT0;

    /* Payload parity */
    {
        uint32_t p = payload;
        p ^= p >> 16; p ^= p >> 8; p ^= p >> 4; p ^= p >> 2; p ^= p >> 1;
        slot_table[idx++] = (p & 1) ? ARR_BIT1 : ARR_BIT0;
    }

    return idx;
}

static void sdio_dma_send(int count)
{
    DMA_InitTypeDef dma = {0};

    USB_INT_EN_REG = 0;                 /* disable USB IRQ */

    TIM3x->CNT = 0;

    /* Configure DMA1 Channel 3: memory -> TIM3 ATRLR */
    DMA_DeInit(DMA1_Channel3);
    dma.DMA_PeripheralBaseAddr = (uint32_t)&TIM3x->ATRLR;
    dma.DMA_MemoryBaseAddr     = (uint32_t)slot_table;
    dma.DMA_DIR                = DMA_DIR_PeripheralDST;
    dma.DMA_BufferSize         = count;
    dma.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    dma.DMA_MemoryDataSize     = DMA_MemoryDataSize_HalfWord;
    dma.DMA_Mode               = DMA_Mode_Normal;
    dma.DMA_Priority           = DMA_Priority_VeryHigh;
    dma.DMA_M2M                = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel3, &dma);
    DMA_Cmd(DMA1_Channel3, ENABLE);

    TIM3x->CTLR1 |= 0x01;               /* CEN: start timer */

    while (DMA_GetFlagStatus(DMA1_FLAG_TC3) == RESET)
        ;                                /* wait for DMA completion */
    DMA_ClearFlag(DMA1_FLAG_TC3);

    TIM3x->CTLR1 &= ~0x01;              /* stop timer */
    DMA_Cmd(DMA1_Channel3, DISABLE);

    USB_INT_EN_REG = 0x27;              /* re-enable USB IRQ */
}

/* ================================================================
 * RX: Software open-drain bit-bang (from sub_341A post-DMA)
 * ================================================================ */

static uint32_t sdio_read_response(void)
{
    uint32_t result = 0;
    int i, timeout;

    pa7_mode(0x7);                      /* AF open-drain */

    /* Enable pull-up assist (PA6 HIGH through 1K to PA7)
     * This provides the bus-high level when we release the open-drain pin.
     * Without this, the line would float and target couldn't signal. */
    GPIOA->CFGLR = (GPIOA->CFGLR & ~(0xFuL << 24)) | (0x3uL << 24);
    *(volatile uint32_t *)0x40010810 = (1u << 6);  /* PA6 = HIGH */

    for (i = 31; i >= 0; i--) {
        /* Start pulse: pull low ~2 ticks */
        GPIOA_BCR_REG = SWDIO_BSHR_SET;
        TIM8x->CNT = 0;
        while (TIM8x->CNT <= 1);

        /* Release bus (open-drain high-Z) */
        GPIOA_BSHR_REG = SWDIO_BSHR_SET;
        TIM8x->CNT = 0;
        while (TIM8x->CNT == 0);

        /* Sample PA7 */
        result <<= 1;
        if (!(GPIOA_INDR_REG & SWDIO_BSHR_SET)) {
            /* Target pulled low = bit 0; wait for release */
            timeout = 100;
            while (!(GPIOA_INDR_REG & SWDIO_BSHR_SET) && --timeout > 0)
                ;
        }
        /* else: line HIGH = bit 1 (already shifted in as 0→1 via <<=) */

        /* Frame gap */
        TIM8x->CNT = 0;
        while (TIM8x->CNT <= 1);
    }

    pa7_mode(0xB);                      /* restore AF push-pull */

    /* Disable pull-up assist (PA6 back to floating input) */
    GPIOA->CFGLR = (GPIOA->CFGLR & ~(0xFuL << 24)) | (0x4uL << 24);

    return result;
}

/* ================================================================
 * Public API
 * ================================================================ */

int sdio_xfer(uint8_t cmd, uint32_t payload, uint32_t *resp)
{
    int count = build_slot_frame(cmd, payload);

    pa7_mode(0xB);                      /* ensure AF push-pull for TX */
    sdio_dma_send(count);

    if (resp) {
        *resp = sdio_read_response();
    } else {
        sdio_read_response();           /* clock out response, discard */
    }

    return WIRE_OK;
}

int sdio_activate(void)
{
    uint32_t resp;

    sdio_init();

    /* Magic words from sub_3A78 @ 0x3A92 */
    sdio_xfer(0x7E, 0x5AA50401, &resp);
    sdio_xfer(0x7D, 0x5AA80403, &resp);

    return WIRE_OK;
}
