/**
 * @file    wire_phy.c
 * @brief   WCH two-wire bit-bang host engine — PA7(data) + PA5(clock) + PA6(pullup)
 *
 * 移植自 kimi_workspace\fw_wire\下位机_bitbang_伪代码.c 与树 A User\wire.c,
 * 拍序逐段对照 WCH-LinkE-APP-IAP_v2.bin 反汇编 (2026-09-06 裁决, 见
 * handover_review_20260906):
 *   - 地址段 {addr[6:0],RW}: 读 0x5B14 仅 slli(RW=0), 写 0x620C-0x620E slli+ori(RW=1)
 *   - 地址偶校验循环 0x5B1A-0x5B32, 结果随地址段发送
 *   - START: 写 0x5BDE / 读 0x622A, STOP 0x6156
 *   - TURN1 写路径 0x5CEE-0x5ED4: 释放→时钟1→ODR0→时钟2高**立即采样**→时钟2低
 *     →时钟3(边沿先行)→ODR0+推挽驱0→时钟4→释放→时钟5→夺回
 *   - TURN2 同构, 时钟3 处驱 1 (规格书 §4)
 *   - 读路径 TURN1 无前置 ODR 下拉 (上拉偏置下采样); TURN2 为 2 拍变体 (树 A 已核)
 *   - NACK 校验器 0xC39E: 上层原帧重发 0xC8 次 (dmi_frame)
 * 时序: TIM2 自由计数, 1 tick = 1.125us; 半位档 8/4/1/nop 拍 (规格书 §5)。
 */

#include "wire_phy.h"

/* 采样相位调试旋钮: 默认 0 = 升沿即采样 (官方行为; 0x5D6A 采样紧贴升沿) */
uint8_t g_wire_sample_phase = 0;

static uint8_t g_speed_gear = WIRE_SPD_GEAR1;

/* ================================================================
 * GPIO primitives (CFGLR — 引脚 5/6/7 都在低半字节区)
 * ================================================================ */

static inline void sdio_output(void)
{
    GPIOA_CFGLR_REG = (GPIOA_CFGLR_REG & ~SWDIO_CFGLR_MASK) | SWDIO_OUT_PP;
}

static inline void sdio_input(void)
{
    GPIOA_CFGLR_REG = (GPIOA_CFGLR_REG & ~SWDIO_CFGLR_MASK) | SWDIO_IN_PUPD;
}

static inline void sclk_output(void)
{
    GPIOA_CFGLR_REG = (GPIOA_CFGLR_REG & ~SWCLK_CFGLR_MASK) | SWCLK_OUT_PP;
}

static inline void sclk_release(void)   /* 空闲: 浮空输入 */
{
    GPIOA_CFGLR_REG &= ~SWCLK_CFGLR_MASK;
}

static inline void sdio_high(void) { GPIOA_BSHR_REG = SWDIO_BSHR_SET; }
static inline void sdio_low(void)  { GPIOA_BCR_REG  = SWDIO_BSHR_SET; }
static inline void sclk_high(void) { GPIOA_BSHR_REG = SWCLK_BSHR_SET; }
static inline void sclk_low(void)  { GPIOA_BCR_REG  = SWCLK_BSHR_SET; }
static inline int  sdio_read(void) { return (int)((GPIOA_INDR_REG >> SWDIO_BIT) & 1uL); }

/* 外部 1K 上拉辅助 (PA6, 对应官方 PC6 两阶段):
 * boot 态浮空; 首次 attach 时切 50MHz 推挽输出高并永久保持
 * (官方 PC6 激活后即静态偏置, 不随事务翻转) */
void wire_pullup_assist(uint8_t on)
{
    if (on) {
        GPIOA_CFGLR_REG = (GPIOA_CFGLR_REG & ~PULLUP_CFGLR_MASK) | PULLUP_OUT_PP;
        GPIOA_BSHR_REG  = PULLUP_BSHR_SET;
    } else {
        GPIOA_CFGLR_REG = (GPIOA_CFGLR_REG & ~PULLUP_CFGLR_MASK) | PULLUP_IN_FLOAT;
    }
}

/* ================================================================
 * Timing
 * ================================================================ */

void wire_delay_ticks(uint32_t ticks)
{
    uint16_t start = TIM2->CNT;
    while ((uint16_t)(TIM2->CNT - start) < (uint16_t)ticks) {
        /* 自由计数, 16bit 环回安全 */
    }
}

static void half_bit(void)
{
    static const uint8_t ticks_tab[4] = {
        0,                          /* gear0: nop */
        HALF_BIT_TICKS_G1,          /* 8 拍 */
        HALF_BIT_TICKS_G2,          /* 4 拍 */
        HALF_BIT_TICKS_G3,          /* 1 拍 */
    };
    uint8_t t;
    if (g_speed_gear == WIRE_SPD_GEAR0) {
        __asm__ volatile ("nop\nnop\nnop\nnop");
        return;
    }
    t = ticks_tab[g_speed_gear & 3u];
    if (t) wire_delay_ticks(t);
}

void wire_set_speed(uint8_t gear)
{
    g_speed_gear = (gear > WIRE_SPD_GEAR3) ? WIRE_SPD_GEAR1 : gear;
}

uint8_t wire_get_speed(void) { return g_speed_gear; }

/* ================================================================
 * Bit level — MSB 优先
 * ================================================================ */

/* host→target: 摆数据→半位→升沿(target 采样)→半位→降沿 (规格书 §2) */
static void send_bit(int b)
{
    if (b) sdio_high(); else sdio_low();
    half_bit();
    sclk_high();
    half_bit();
    sclk_low();
}

/* target→host: 升沿→采样→半位→降沿→半位 (官方 0x64F2 升沿后立即读) */
static int recv_bit(void)
{
    int b;
    sclk_high();
    switch (g_wire_sample_phase) {
    case 1: wire_delay_ticks(2); break;
    case 2: wire_delay_ticks(4); break;
    case 3: wire_delay_ticks(6); break;
    default: break;                 /* 0: 升沿即采样 (官方) */
    }
    b = sdio_read();
    half_bit();
    sclk_low();
    half_bit();
    return b;
}

static void send_byte_msb(uint8_t v)  { int i; for (i = 0; i < 8;  i++) send_bit((v >> (7 - i))  & 1); }
static void send_u32_msb(uint32_t v)  { int i; for (i = 0; i < 32; i++) send_bit((v >> (31 - i)) & 1); }

static uint32_t recv_u32_msb(void)
{
    uint32_t v = 0; int i;
    for (i = 0; i < 32; i++) { v = (v << 1) | (uint32_t)recv_bit(); }
    return v;
}

static uint8_t even_parity_u8(uint8_t v)
{
    v ^= v >> 4; v ^= v >> 2; v ^= v >> 1; return (uint8_t)(v & 1u);
}

static uint8_t even_parity_u32(uint32_t v)
{
    v ^= v >> 16; v ^= v >> 8; v ^= v >> 4; v ^= v >> 2; v ^= v >> 1;
    return (uint8_t)(v & 1u);
}

/* ================================================================
 * Frame boundaries
 * ================================================================ */

/* START: 时钟高时数据 1→0。读写两路径引导沿不同, 原样复刻:
 * 写(0x5BDE): PA13=1,半位, PA14=1,半位, PA13=0,半位, PA14=0,半位
 * 读(0x622A): PA14=1&PA13=1 紧挨,半位, PA13=0,半位, PA14=0,半位 */
static void wire_start(uint8_t op)
{
    if (op == DMI_OP_WRITE) { sdio_high(); half_bit(); }
    else                    { sclk_high(); sdio_high(); }
    sclk_high(); half_bit();
    sdio_low();  half_bit();
    sclk_low();  half_bit();
}

/* STOP: 时钟高时数据 0→1, 完成后两线释放进空闲态 (0x6156) */
static void wire_stop(void)
{
    sdio_output(); sdio_low();  half_bit();
    sclk_high();               half_bit();
    sdio_high();               half_bit();
    sdio_input();  sdio_high();   /* 空闲: 内部上拉偏置 (PA6 辅助为静态) */
    sclk_release();
}

/* ================================================================
 * Turnaround (写路径) — 5 拍, 逐拍对照 0x5CEE-0x5ED4
 * pre_bias:  0 = 时钟1 后 ODR=0 弱下拉 (写 TURN1/TURN2 官方行为)
 * redrive:   时钟3 处 ODR+推挽驱动的值 (TURN1=0, TURN2=1)
 * 返回时钟2 高电平立即采样的状态位: 0=ACK, 1=NACK
 * ================================================================ */

static int wire_turn5_write(int pre_bias, int redrive)
{
    int ack;

    sdio_input();                                               /* 1. 释放(ODR 不动) */
    sclk_high(); half_bit(); sclk_low();                        /* 2. 时钟1 */
    if (pre_bias) sdio_high(); else sdio_low();                 /* 3. ODR 弱偏置 */
    half_bit();
    sclk_high();                                                /* 4. 时钟2 */
    ack = sdio_read();                                          /*    立即采样 */
    half_bit(); sclk_low();
    sdio_input();                                               /* 5. 重锁输入态(官方 0x5D94) */
    half_bit();
    sclk_high(); half_bit(); sclk_low();                        /* 6. 时钟3 (边沿先行) */
    if (redrive) sdio_high(); else sdio_low();                  /*    ODR 偏置 */
    sdio_output();                                              /*    推挽夺回 */
    half_bit();
    sclk_high(); half_bit(); sclk_low();                        /* 7. 时钟4 */
    sdio_input();                                               /*    之后释放 */
    half_bit();
    sclk_high(); half_bit(); sclk_low();                        /* 8. 时钟5 */
    if (redrive) sdio_high(); else sdio_low();
    sdio_output();                                              /*    之后夺回 */
    half_bit();
    return ack;
}

/* ================================================================
 * 写事务 (官方写路径): START(写) → addr8+校验 → TURN1 → data32+校验 → TURN2 → STOP
 * ================================================================ */

static int wire_write(uint8_t addr, uint32_t data, int *ack1_out)
{
    int ack1, ack2;
    uint8_t ab = (uint8_t)((addr << 1) | 1u);            /* RW=1 (0x620E ori) */

    sdio_output(); sclk_output();
    wire_start(DMI_OP_WRITE);
    send_byte_msb(ab);
    send_bit(even_parity_u8(ab));
    ack1 = wire_turn5_write(0, 0);
    send_u32_msb(data);
    send_bit(even_parity_u32(data));
    ack2 = wire_turn5_write(0, 1);
    wire_stop();
    if (ack1_out) *ack1_out = ack1;
    return ack2;
}

/* ================================================================
 * 读事务 (官方读路径 0x622A-0x6790):
 * START(读) → addr8+校验 → TURN1(无前置下拉, 拍2采样, 时钟3 舞步)
 * → 收 32bit+校验(丢弃) → TURN2(2 拍变体) → STOP
 * ================================================================ */

static int wire_read(uint8_t addr, uint32_t *data, int *ack1_out)
{
    int ack1, ack2;
    uint8_t ab = (uint8_t)(addr << 1);                   /* RW=0 (0x5B14 slli) */

    sdio_output(); sclk_output();
    /* START 读变体 */
    sclk_high(); sdio_high();
    half_bit();
    sdio_low();  half_bit();
    sclk_low();  half_bit();

    send_byte_msb(ab);
    send_bit(even_parity_u8(ab));

    /* TURN1: 释放(保持上拉偏置, 官方读路径无前置 ODR 下拉) */
    sdio_input(); sdio_high();
    sclk_high(); half_bit(); sclk_low(); half_bit();     /* 时钟1 */
    sclk_high();                                         /* 时钟2 */
    ack1 = sdio_read();
    half_bit(); sclk_low(); half_bit();
    /* 官方序: 时钟3 边沿先行, 之后 ODR=0 + 推挽驱 0 */
    sclk_high(); half_bit(); sclk_low(); half_bit();     /* 时钟3 */
    sdio_low();
    sdio_output();
    sclk_high(); half_bit(); sclk_low(); half_bit();     /* 时钟4 */
    sdio_input();  sdio_high();                          /* 释放, 上拉偏置 */
    sclk_high(); half_bit(); sclk_low(); half_bit();     /* 时钟5 */

    /* 数据段: 目标驱动, host 上拉偏置下采样; 校验位采样即弃 (官方 0x6540) */
    *data = recv_u32_msb();
    (void)recv_bit();

    /* TURN2 (读路径 2 拍变体, 树 A wire.c 已核): 时钟→ODR0→时钟高采样 */
    sdio_output(); sdio_low();
    sclk_high(); half_bit(); sclk_low(); half_bit();
    sdio_low();
    sclk_high();
    ack2 = sdio_read();
    half_bit(); sclk_low(); half_bit();

    wire_stop();
    if (ack1_out) *ack1_out = ack1;
    return ack2;
}

int wire_xfer(uint8_t addr, uint8_t op, uint32_t *data)
{
    if (data == 0) return WIRE_ERR;
    if (op == DMI_OP_WRITE) return wire_write(addr, *data, 0);
    if (op == DMI_OP_READ)  return wire_read(addr, data, 0);
    return WIRE_ERR;
}

int dmi_write(uint8_t addr, uint32_t v)
{
    uint32_t d = v;
    return wire_xfer(addr & 0x7Fu, DMI_OP_WRITE, &d);
}

int dmi_read(uint8_t addr, uint32_t *v)
{
    return wire_xfer(addr & 0x7Fu, DMI_OP_READ, v);
}

/* ================================================================
 * Link activation — 官方 0x8003A78 算法 (FD与QE分析报告确证):
 * 魔术字 ×2 → 速度归档1 → 100 空时钟 → 读 0x7D 校验高16位==0x5AA5,
 * 失败重试 60 次, 全失败返回 -1
 * ================================================================ */

void wire_idle_clocks(uint32_t n)
{
    uint32_t i;
    sdio_output(); sclk_output();
    sdio_high();   sclk_high();
    for (i = 0; i < n; i++) {
        sclk_low();  wire_delay_ticks(HALF_BIT_TICKS_G1);
        sclk_high(); wire_delay_ticks(HALF_BIT_TICKS_G1);
    }
}

int wire_attach_verify(void)
{
    uint32_t d, v;
    int attempt;

    wire_pullup_assist(1);                           /* 官方 PC6 第二阶段: 推挽高并保持 */

    for (attempt = 0; attempt < (int)LINK_ATTACH_RETRIES; attempt++) {
        d = LINK_MAGIC1_VAL;
        if (wire_write(LINK_MAGIC1_ADDR, d, 0) != WIRE_ACK) { Delay_Ms(1); continue; }
        d = LINK_MAGIC2_VAL;
        if (wire_write(LINK_MAGIC2_ADDR, d, 0) != WIRE_ACK) { Delay_Ms(1); continue; }

        g_speed_gear = WIRE_SPD_GEAR1;                   /* 官方: attach 后归默认档 */
        wire_idle_clocks(100);

        v = 0;
        if (wire_read(LINK_READBACK_ADDR, &v, 0) == WIRE_ACK &&
            (v & 0xFFFF0000uL) == LINK_READBACK_MAGIC) {
            return WIRE_ACK;
        }
        Delay_Ms(1);                                     /* 官方 backoff */
    }
    return WIRE_ERR;
}

/* ================================================================
 * Init
 * ================================================================ */

void wire_init(void)
{
    wire_gpio_init();
    wire_timer_init();
}

void wire_session_reset(void)
{
    /* 官方 0x0D-01 调 0x3A1A: 引脚重配回空闲态, 不发任何总线活动 */
    wire_gpio_init();
}
