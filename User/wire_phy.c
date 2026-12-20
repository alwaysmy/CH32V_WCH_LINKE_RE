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

static inline __attribute__((always_inline)) void sdio_output(void)
{
    GPIOA_CFGLR_REG = (GPIOA_CFGLR_REG & ~SWDIO_CFGLR_MASK) | SWDIO_OUT_PP;
}

static inline __attribute__((always_inline)) void sdio_input(void)
{
    GPIOA_CFGLR_REG = (GPIOA_CFGLR_REG & ~SWDIO_CFGLR_MASK) | SWDIO_IN_PUPD;
}

static inline __attribute__((always_inline)) void sclk_output(void)
{
    GPIOA_CFGLR_REG = (GPIOA_CFGLR_REG & ~SWCLK_CFGLR_MASK) | SWCLK_OUT_PP;
}

static inline __attribute__((always_inline)) void sclk_release(void)   /* 空闲: 浮空输入 (0b0100) */
{
    GPIOA_CFGLR_REG = (GPIOA_CFGLR_REG & ~SWCLK_CFGLR_MASK) | (0x4uL << SWCLK_CFGLR_SHIFT);
}

static inline __attribute__((always_inline)) void sdio_high(void) { GPIOA_BSHR_REG = SWDIO_BSHR_SET; }
static inline __attribute__((always_inline)) void sdio_low(void)  { GPIOA_BCR_REG  = SWDIO_BSHR_SET; }
static inline __attribute__((always_inline)) void sclk_high(void) { GPIOA_BSHR_REG = SWCLK_BSHR_SET; }
static inline __attribute__((always_inline)) void sclk_low(void)  { GPIOA_BCR_REG  = SWCLK_BSHR_SET; }
static inline __attribute__((always_inline)) int  sdio_read(void) { return (int)((GPIOA_INDR_REG >> SWDIO_BIT) & 1uL); }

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
        __asm__ volatile (
            "nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\n"
            "nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\n"
            "nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\n"
        );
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

static void send_u32_msb(uint32_t v)
{
    int i;
    if (g_speed_gear == WIRE_SPD_GEAR0) {
        for (i = 0; i < 32; i++) {
            if (v & 0x80000000uL) sdio_high(); else sdio_low();
            v <<= 1;
            __asm__ volatile ("nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\n");
            sclk_high();
            __asm__ volatile ("nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\n");
            sclk_low();
        }
        return;
    }
    for (i = 0; i < 32; i++) send_bit((v >> (31 - i)) & 1);
}

static uint32_t recv_u32_msb(void)
{
    uint32_t v = 0;
    int i;
    if (g_speed_gear == WIRE_SPD_GEAR0 && g_wire_sample_phase == 0u) {
        for (i = 0; i < 32; i++) {
            sclk_high();
            __asm__ volatile ("nop\nnop\nnop\nnop\n");
            v = (v << 1) | (uint32_t)sdio_read();
            __asm__ volatile ("nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\n");
            sclk_low();
            __asm__ volatile ("nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\n");
        }
        return v;
    }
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
    half_bit();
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
    half_bit();                                                 /* 补足前一位 sclk_low 低电平半拍 */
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
 * Gear 0 高速全内联 bit-bang (144 MHz SYSCLK, 驻留 .highcode SRAM 零等待执行)
 *   - 采用紧致汇编递减循环 (~2-3 cycles/iter ≈ 14-21 ns @144MHz), 体积 ~1.5KB
 *   - 初始默认参数保守起跳, 经 0x0D-F2 实测扫频后锁定最优值
 * ================================================================ */

#define WIRE_HIGHCODE   __attribute__((section(".highcode"), noinline, optimize("O2")))

uint8_t g_g0_pp_loops        = 12u;
uint8_t g_g0_turn_loops      = 16u;
uint8_t g_g0_rx_hi_loops     = 5u;
uint8_t g_g0_rx_lo_loops     = 4u;
uint8_t g_g0_pair_gap_loops  = 100u;
uint8_t g_g0_inter_gap_loops = 100u;
uint8_t g_g0_burst_flags     = 0u; /* bit0: keep sclk_output between frames */

void wire_set_g0_profile(uint8_t turbo_72m)
{
    if (turbo_72m) {
        /* 经 150x64KB (9.6MB) 4096B-URB 连续压测实测 0 误码 / 0 超时 (~285 KB/s):
         * 使用 g0_read_frame_locked (pp=2) 保证 9-bit TX 与 32-bit RX 全周期裕量 */
        g_g0_pp_loops        = 2u;
        g_g0_turn_loops      = 6u;
        g_g0_rx_hi_loops     = 0u;
        g_g0_rx_lo_loops     = 2u;
        g_g0_pair_gap_loops  = 94u;
        g_g0_inter_gap_loops = 94u;
        g_g0_burst_flags     = 0u;
    } else {
        g_g0_pp_loops        = 12u;
        g_g0_turn_loops      = 16u;
        g_g0_rx_hi_loops     = 5u;
        g_g0_rx_lo_loops     = 4u;
        g_g0_pair_gap_loops  = 100u;
        g_g0_inter_gap_loops = 100u;
        g_g0_burst_flags     = 0u;
    }
}

static inline __attribute__((always_inline)) void g0_delay_loops(uint32_t n)
{
    if (n == 0uL) return;
    __asm__ volatile (
        "1: addi %0, %0, -1\n"
        "   bnez %0, 1b\n"
        : "+r"(n)
    );
}

static inline __attribute__((always_inline)) void g0_send_bit_p(int b, uint32_t pp)
{
    if (b) sdio_high(); else sdio_low();
    g0_delay_loops(pp);
    sclk_high();
    g0_delay_loops(pp);
    sclk_low();
}

static inline __attribute__((always_inline)) int g0_turn5_write_p(int pre_bias, int redrive, uint32_t pp, uint32_t trn)
{
    int ack;

    sdio_input();
    g0_delay_loops(trn);
    sclk_high(); g0_delay_loops(trn); sclk_low();
    if (pre_bias) sdio_high(); else sdio_low();
    g0_delay_loops(trn);
    sclk_high();
    ack = sdio_read();
    g0_delay_loops(trn); sclk_low();
    sdio_input();
    g0_delay_loops(trn);
    sclk_high(); g0_delay_loops(trn); sclk_low();
    if (redrive) sdio_high(); else sdio_low();
    sdio_output();
    g0_delay_loops(pp);
    sclk_high(); g0_delay_loops(pp); sclk_low();
    sdio_input();
    g0_delay_loops(trn);
    sclk_high(); g0_delay_loops(trn); sclk_low();
    if (redrive) sdio_high(); else sdio_low();
    sdio_output();
    g0_delay_loops(pp);
    return ack;
}

static inline __attribute__((always_inline)) int g0_write_frame_locked(
    uint8_t ab, uint8_t p_ab, uint32_t data, int *ack1_out, uint32_t pp, uint32_t trn)
{
    int ack1, ack2, i;
    uint8_t p_da = even_parity_u32(data);
    uint32_t d = data;

    sdio_output();
    /* START (write variant) */
    sdio_high(); g0_delay_loops(pp);
    sclk_high(); g0_delay_loops(pp);
    sdio_low();  g0_delay_loops(pp);
    sclk_low();  g0_delay_loops(pp);

    for (i = 7; i >= 0; i--) {
        g0_send_bit_p((ab >> i) & 1, pp);
    }
    g0_send_bit_p(p_ab, pp);

    ack1 = g0_turn5_write_p(0, 0, pp, trn);

    for (i = 0; i < 32; i++) {
        if (d & 0x80000000uL) sdio_high(); else sdio_low();
        d <<= 1;
        g0_delay_loops(pp);
        sclk_high();
        g0_delay_loops(pp);
        sclk_low();
    }
    g0_send_bit_p(p_da, pp);

    ack2 = g0_turn5_write_p(0, 1, pp, trn);

    /* STOP (保持 sclk_output 高电平, 由外层释放) */
    sdio_output(); sdio_low();  g0_delay_loops(pp);
    sclk_high();                g0_delay_loops(pp);
    sdio_high();                g0_delay_loops(pp);
    if (ack1_out) *ack1_out = ack1;
    return ack2;
}

static inline __attribute__((always_inline)) int g0_read_frame_locked(
    uint8_t ab, uint8_t p_ab, uint32_t *data, int *ack1_out,
    uint32_t pp, uint32_t trn, uint32_t rxh, uint32_t rxl)
{
    int ack1, i;
    uint32_t v = 0uL;

    sdio_output();
    /* START (read variant) */
    sclk_high(); sdio_high(); g0_delay_loops(pp);
    sdio_low();  g0_delay_loops(pp);
    sclk_low();  g0_delay_loops(pp);

    for (i = 7; i >= 0; i--) {
        g0_send_bit_p((ab >> i) & 1, pp);
    }
    g0_send_bit_p(p_ab, pp);

    /* TURN1 (read variant) */
    sdio_input(); sdio_high();
    g0_delay_loops(trn);
    sclk_high(); g0_delay_loops(trn); sclk_low(); g0_delay_loops(trn);     /* 时钟1 */
    sclk_high();                                                           /* 时钟2 */
    ack1 = sdio_read();
    g0_delay_loops(trn); sclk_low(); g0_delay_loops(trn);
    sclk_high(); g0_delay_loops(trn); sclk_low();                          /* 时钟3 */
    sdio_low();
    sdio_output();
    g0_delay_loops(pp);
    sclk_high(); g0_delay_loops(pp); sclk_low();                           /* 时钟4 */
    sdio_input();
    g0_delay_loops(trn);
    sclk_high(); g0_delay_loops(trn); sclk_low(); g0_delay_loops(trn);     /* 时钟5 */

    /* 数据段: 升沿后避开杜邦线振铃(~28ns)再采样 */
    for (i = 0; i < 32; i++) {
        GPIOA_BSHR_REG = SWCLK_BSHR_SET;
        __asm__ volatile ("nop\nnop\nnop\nnop\n");
        v = (v << 1) | (uint32_t)((GPIOA_INDR_REG >> SWDIO_BIT) & 1uL);
        g0_delay_loops(rxh);
        GPIOA_BCR_REG = SWCLK_BSHR_SET;
        g0_delay_loops(rxl);
    }
    /* 校验位 (丢弃) */
    sclk_high(); g0_delay_loops(pp); sclk_low(); g0_delay_loops(pp);

    /* TURN2 (读路径 2 拍变体) */
    sdio_output(); sdio_low();
    sclk_high(); g0_delay_loops(pp); sclk_low(); g0_delay_loops(pp);
    sdio_low();
    sclk_high();
    (void)sdio_read();
    g0_delay_loops(pp); sclk_low(); g0_delay_loops(pp);

    /* STOP (保持 sclk_output 高电平, 由外层释放) */
    sdio_output(); sdio_low();  g0_delay_loops(pp);
    sclk_high();                g0_delay_loops(pp);
    sdio_high();                g0_delay_loops(pp);

    *data = v;
    if (ack1_out) *ack1_out = ack1;
    return ack1;
}

static int WIRE_HIGHCODE wire_write_gear0(uint8_t addr, uint32_t data, int *ack1_out)
{
    int ack2;
    uint8_t ab = (uint8_t)((addr << 1) | 1u);
    uint8_t p_ab = even_parity_u8(ab);
    /* 单帧控制 DMI 保护下限: 即使处于 72M turbo 模式也不把单帧写压到 0 setup */
    uint32_t pp  = (g_g0_pp_loops < 4u) ? 4uL : (uint32_t)g_g0_pp_loops;
    uint32_t trn = (g_g0_turn_loops < 10u) ? 10uL : (uint32_t)g_g0_turn_loops;

    usb_transport_irq_lock();
    sclk_output();
    ack2 = g0_write_frame_locked(ab, p_ab, data, ack1_out, pp, trn);
    sdio_input(); sdio_high();
    sclk_release();
    usb_transport_irq_unlock();
    wire_delay_ticks(2uL);
    return ack2;
}

static int WIRE_HIGHCODE wire_read_gear0(uint8_t addr, uint32_t *data, int *ack1_out)
{
    int ack1;
    uint8_t ab = (uint8_t)(addr << 1);
    uint8_t p_ab = even_parity_u8(ab);
    /* 单帧控制 DMI 保护下限: 避免 turbo 模式下非展开读采样裕量不足 */
    uint32_t pp  = (g_g0_pp_loops < 4u) ? 4uL : (uint32_t)g_g0_pp_loops;
    uint32_t trn = (g_g0_turn_loops < 10u) ? 10uL : (uint32_t)g_g0_turn_loops;
    uint32_t rxh = (g_g0_rx_hi_loops < 2u) ? 2uL : (uint32_t)g_g0_rx_hi_loops;
    uint32_t rxl = (g_g0_rx_lo_loops < 4u) ? 4uL : (uint32_t)g_g0_rx_lo_loops;

    usb_transport_irq_lock();
    sclk_output();
    ack1 = g0_read_frame_locked(ab, p_ab, data, ack1_out, pp, trn, rxh, rxl);
    sdio_input(); sdio_high();
    sclk_release();
    usb_transport_irq_unlock();
    wire_delay_ticks(2uL);
    return ack1;
}

/* 编译期展开高速读帧 (用于目标 PLL 提频后 pp=0, rx_hi=0):
 * 寄存器常驻 GPIOA 基址与掩码, 零全局访存, 32bit RX 全展开;
 * 72MHz 目标 SWCLK 同步器要求高低电平 >= 4~5 目标周期 (~56~70ns @144MHz):
 * TX/START/TURN2/STOP 8 nop (~56ns), RX LOW 10 nop (~70ns) */
#define G0_TX_NOP6() __asm__ volatile ("nop\nnop\nnop\nnop\nnop\nnop\n")

#define G0_TX_C_BIT(gp, clk, dio, bitval) do { \
    if (bitval) (gp)->BSHR = (dio); else (gp)->BCR = (dio); \
    G0_TX_NOP6(); \
    (gp)->BSHR = (clk); \
    G0_TX_NOP6(); \
    (gp)->BCR  = (clk); \
    __asm__ volatile ("nop\nnop\nnop\nnop\n"); \
} while (0)

#define G0_RX_BIT_FAST2(gp, clk, v) do { \
    (gp)->BSHR = (clk); \
    __asm__ volatile ("nop\nnop\nnop\nnop\n"); \
    (v) = ((v) << 1) | (((gp)->INDR >> SWDIO_BIT) & 1uL); \
    (gp)->BCR  = (clk); \
    __asm__ volatile ("nop\nnop\nnop\n"); \
} while (0)

#define G0_RX_BIT_FAST3(gp, clk, v) do { \
    (gp)->BSHR = (clk); \
    __asm__ volatile ("nop\nnop\nnop\nnop\n"); \
    (v) = ((v) << 1) | (((gp)->INDR >> SWDIO_BIT) & 1uL); \
    (gp)->BCR  = (clk); \
    __asm__ volatile ("nop\nnop\nnop\nnop\nnop\nnop\nnop\nnop\n"); \
} while (0)

#define G0_REPEAT8(M, gp, clk, v) \
    M(gp, clk, v); M(gp, clk, v); M(gp, clk, v); M(gp, clk, v); \
    M(gp, clk, v); M(gp, clk, v); M(gp, clk, v); M(gp, clk, v)

#define G0_REPEAT32(M, gp, clk, v) \
    G0_REPEAT8(M, gp, clk, v); G0_REPEAT8(M, gp, clk, v); \
    G0_REPEAT8(M, gp, clk, v); G0_REPEAT8(M, gp, clk, v)

static inline __attribute__((always_inline)) int g0_read_frame_turbo(
    uint8_t ab, uint8_t p_ab, uint32_t *data, uint32_t trn, uint32_t rx_lo)
{
    GPIO_TypeDef *const gp = GPIOA;
    const uint32_t clk = SWCLK_BSHR_SET;
    const uint32_t dio = SWDIO_BSHR_SET;
    uint32_t cfglr_base = gp->CFGLR & ~SWDIO_CFGLR_MASK;
    uint32_t cfglr_out  = cfglr_base | SWDIO_OUT_PP;
    uint32_t cfglr_in   = cfglr_base | SWDIO_IN_PUPD;
    uint32_t v = 0uL;
    int ack1;

    gp->CFGLR = cfglr_out;
    /* START (read variant) */
    gp->BSHR = clk | dio; G0_TX_NOP6();
    gp->BCR  = dio;       G0_TX_NOP6();
    gp->BCR  = clk;       G0_TX_NOP6();

    /* 9-bit constant address + parity (fully constant-folded) */
    G0_TX_C_BIT(gp, clk, dio, (ab >> 7) & 1u);
    G0_TX_C_BIT(gp, clk, dio, (ab >> 6) & 1u);
    G0_TX_C_BIT(gp, clk, dio, (ab >> 5) & 1u);
    G0_TX_C_BIT(gp, clk, dio, (ab >> 4) & 1u);
    G0_TX_C_BIT(gp, clk, dio, (ab >> 3) & 1u);
    G0_TX_C_BIT(gp, clk, dio, (ab >> 2) & 1u);
    G0_TX_C_BIT(gp, clk, dio, (ab >> 1) & 1u);
    G0_TX_C_BIT(gp, clk, dio, (ab >> 0) & 1u);
    G0_TX_C_BIT(gp, clk, dio, p_ab & 1u);

    /* TURN1 (read variant) */
    gp->CFGLR = cfglr_in;
    gp->BSHR  = dio;
    g0_delay_loops(trn);
    gp->BSHR = clk; g0_delay_loops(trn); gp->BCR = clk; g0_delay_loops(trn); /* 时钟1 */
    gp->BSHR = clk;                                                           /* 时钟2 */
    ack1 = (int)((gp->INDR >> SWDIO_BIT) & 1uL);
    g0_delay_loops(trn); gp->BCR = clk; g0_delay_loops(trn);
    gp->BSHR = clk; g0_delay_loops(trn); gp->BCR = clk;                       /* 时钟3 */
    gp->BCR  = dio;
    gp->CFGLR = cfglr_out;
    G0_TX_NOP6();
    gp->BSHR = clk; G0_TX_NOP6(); gp->BCR = clk;                              /* 时钟4 */
    gp->CFGLR = cfglr_in;
    g0_delay_loops(trn);
    gp->BSHR = clk; g0_delay_loops(trn); gp->BCR = clk; g0_delay_loops(trn);  /* 时钟5 */

    /* 32-bit RX unrolled (仅保留 2 份以节省 SRAM) */
    if (rx_lo <= 2uL) {
        G0_REPEAT32(G0_RX_BIT_FAST2, gp, clk, v);
    } else {
        G0_REPEAT32(G0_RX_BIT_FAST3, gp, clk, v);
    }

    /* 校验位 (丢弃) */
    gp->BSHR = clk; G0_TX_NOP6();
    gp->BCR  = clk; G0_TX_NOP6();

    /* TURN2 (读路径 2 拍变体) */
    gp->CFGLR = cfglr_out;
    gp->BCR   = dio;
    gp->BSHR = clk; G0_TX_NOP6();
    gp->BCR  = clk; G0_TX_NOP6();
    gp->BCR  = dio;
    gp->BSHR = clk;
    (void)gp->INDR;
    G0_TX_NOP6();
    gp->BCR  = clk; G0_TX_NOP6();

    /* STOP (保持 sclk_output 高电平) */
    gp->BCR  = dio; G0_TX_NOP6();
    gp->BSHR = clk; G0_TX_NOP6();
    gp->BSHR = dio; G0_TX_NOP6();

    *data = v;
    return ack1;
}

/* Gear 0 双字 PROGBUF 突发读: 每对先读 DATA1(0x05, ab=0x0A, p=0, 不触发 AUTOEXEC),
 * 再读 DATA0(0x04, ab=0x08, p=1, 触发下一对 PROGBUF 预取);
 * 单帧粒度关 USB 中断 (~6.5us < 1 个 USBHS 512B 包时长), 并在帧间 gap 内放行 USBHS ISR 零开销处理 */
int WIRE_HIGHCODE wire_read_data01_burst(uint8_t *dst, uint32_t npairs)
{
    uint32_t p;
    uint32_t pp = (uint32_t)g_g0_pp_loops;
    uint32_t trn = (uint32_t)g_g0_turn_loops;
    uint32_t rxh = (uint32_t)g_g0_rx_hi_loops;
    uint32_t rx_lo = (uint32_t)g_g0_rx_lo_loops;
    uint32_t inter_gap = (uint32_t)g_g0_inter_gap_loops;
    uint32_t pair_gap = (uint32_t)g_g0_pair_gap_loops;
    uint8_t  use_turbo = (g_g0_pp_loops == 0u && g_g0_rx_hi_loops == 0u) ? 1u : 0u;

    for (p = 0uL; p < npairs; p++) {
        uint32_t w0 = 0uL, w1 = 0uL;
        uint32_t tries, ok;
        uint8_t *out = dst + (p << 3);

        ok = 0uL;
        for (tries = 0uL; tries < (uint32_t)DMI_RETRY_MAX; tries++) {
            int r;
            usb_transport_irq_lock();
            sclk_output();
            r = use_turbo ? g0_read_frame_turbo(0x0Au, 0u, &w1, trn, rx_lo)
                          : g0_read_frame_locked(0x0Au, 0u, &w1, 0, pp, trn, rxh, rx_lo);
            sdio_input(); sdio_high(); sclk_release();
            usb_transport_irq_unlock();
            if (r == WIRE_ACK) { ok = 1uL; break; }
            wire_delay_ticks(2uL);
        }
        if (!ok) return -1;
        if (inter_gap) {
            g0_delay_loops(inter_gap);
        }

        ok = 0uL;
        for (tries = 0uL; tries < (uint32_t)DMI_RETRY_MAX; tries++) {
            int r;
            usb_transport_irq_lock();
            sclk_output();
            r = use_turbo ? g0_read_frame_turbo(0x08u, 1u, &w0, trn, rx_lo)
                          : g0_read_frame_locked(0x08u, 1u, &w0, 0, pp, trn, rxh, rx_lo);
            sdio_input(); sdio_high(); sclk_release();
            usb_transport_irq_unlock();
            if (r == WIRE_ACK) { ok = 1uL; break; }
            wire_delay_ticks(2uL);
        }
        if (!ok) return -1;

        out[0] = (uint8_t)w0;
        out[1] = (uint8_t)(w0 >> 8);
        out[2] = (uint8_t)(w0 >> 16);
        out[3] = (uint8_t)(w0 >> 24);
        out[4] = (uint8_t)w1;
        out[5] = (uint8_t)(w1 >> 8);
        out[6] = (uint8_t)(w1 >> 16);
        out[7] = (uint8_t)(w1 >> 24);
        if (pair_gap) {
            g0_delay_loops(pair_gap);
        }
    }
    return 0;
}

/* Gear 0 双字 PROGBUF 突发写: 每对先写 DATA1(0x05, ab=0x0B, p=1, 不触发 AUTOEXEC),
 * 再写 DATA0(0x04, ab=0x09, p=0, 触发 PROGBUF 写入两字);
 * 单帧粒度释放 SCLK 与 USB 中断, 并保留安全写建立时间下限 */
int WIRE_HIGHCODE wire_write_data01_burst(const uint8_t *src, uint32_t npairs)
{
    uint32_t p;
    uint32_t pp        = (g_g0_pp_loops < 4u) ? 4uL : (uint32_t)g_g0_pp_loops;
    uint32_t trn       = (g_g0_turn_loops < 10u) ? 10uL : (uint32_t)g_g0_turn_loops;
    uint32_t inter_gap = (uint32_t)g_g0_inter_gap_loops;
    uint32_t pair_gap  = (uint32_t)g_g0_pair_gap_loops;

    for (p = 0uL; p < npairs; p++) {
        const uint8_t *in = src + (p << 3);
        uint32_t w0 = (uint32_t)in[0] | ((uint32_t)in[1] << 8)
                    | ((uint32_t)in[2] << 16) | ((uint32_t)in[3] << 24);
        uint32_t w1 = (uint32_t)in[4] | ((uint32_t)in[5] << 8)
                    | ((uint32_t)in[6] << 16) | ((uint32_t)in[7] << 24);
        uint32_t tries, ok;

        ok = 0uL;
        for (tries = 0uL; tries < (uint32_t)DMI_RETRY_MAX; tries++) {
            int r;
            usb_transport_irq_lock();
            sclk_output();
            r = g0_write_frame_locked(0x0Bu, 1u, w1, 0, pp, trn);
            sdio_input(); sdio_high(); sclk_release();
            usb_transport_irq_unlock();
            if (r == WIRE_ACK) { ok = 1uL; break; }
            wire_delay_ticks(2uL);
        }
        if (!ok) return -1;
        if (inter_gap) {
            g0_delay_loops(inter_gap);
        }

        ok = 0uL;
        for (tries = 0uL; tries < (uint32_t)DMI_RETRY_MAX; tries++) {
            int r;
            usb_transport_irq_lock();
            sclk_output();
            r = g0_write_frame_locked(0x09u, 0u, w0, 0, pp, trn);
            sdio_input(); sdio_high(); sclk_release();
            usb_transport_irq_unlock();
            if (r == WIRE_ACK) { ok = 1uL; break; }
            wire_delay_ticks(2uL);
        }
        if (!ok) return -1;
        if (pair_gap) {
            g0_delay_loops(pair_gap);
        }
    }
    return 0;
}

/* ================================================================
 * 写事务 (官方写路径): START(写) → addr8+校验 → TURN1 → data32+校验 → TURN2 → STOP
 * ================================================================ */

static int wire_write(uint8_t addr, uint32_t data, int *ack1_out)
{
    int ack1, ack2;
    uint8_t ab = (uint8_t)((addr << 1) | 1u);            /* RW=1 (0x620E ori) */

    if (g_speed_gear == WIRE_SPD_GEAR0 && g_wire_sample_phase == 0u) {
        return wire_write_gear0(addr, data, ack1_out);
    }

    usb_transport_irq_lock();
    sdio_output(); sclk_output();
    wire_start(DMI_OP_WRITE);
    send_byte_msb(ab);
    send_bit(even_parity_u8(ab));
    ack1 = wire_turn5_write(0, 0);
    send_u32_msb(data);
    send_bit(even_parity_u32(data));
    ack2 = wire_turn5_write(0, 1);
    wire_stop();
    usb_transport_irq_unlock();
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

    if (g_speed_gear == WIRE_SPD_GEAR0 && g_wire_sample_phase == 0u) {
        return wire_read_gear0(addr, data, ack1_out);
    }

    usb_transport_irq_lock();
    sdio_output(); sclk_output();
    /* START 读变体 */
    sclk_high(); sdio_high();
    half_bit();
    sdio_low();  half_bit();
    sclk_low();  half_bit();

    send_byte_msb(ab);
    send_bit(even_parity_u8(ab));

    /* TURN1: 释放(保持上拉偏置, 官方 0x6306-0x6332 释放后等半拍再升时钟1) */
    sdio_input(); sdio_high();
    half_bit();
    sclk_high(); half_bit(); sclk_low(); half_bit();     /* 时钟1 */
    sclk_high();                                         /* 时钟2 */
    ack1 = sdio_read();
    half_bit(); sclk_low(); half_bit();
    /* 官方序 0x63e2-0x64d0: 时钟3 降沿后立即 ODR=0+推挽驱0 → 等半拍 → 时钟4 → 释放 → 等半拍 → 时钟5 */
    sclk_high(); half_bit(); sclk_low();                 /* 时钟3 */
    sdio_low();
    sdio_output();
    half_bit();                                          /* Clock 4 前建立半拍 (官方 0x6430) */
    sclk_high(); half_bit(); sclk_low();                 /* 时钟4 */
    sdio_input();                                        /* 释放, 保持 ODR=0 下拉 (官方 0x646c) */
    half_bit();                                          /* Clock 5 前建立半拍 (官方 0x648a) */
    sclk_high(); half_bit(); sclk_low(); half_bit();     /* 时钟5 */

    /* 数据段: 目标驱动, host 上拉偏置下采样; 校验位采样即弃 (官方 0x6540) */
    *data = recv_u32_msb();
    (void)recv_bit();

    /* TURN2 (读路径 2 拍变体, 树 A wire.c 已核): 时钟→ODR0→时钟高 */
    sdio_output(); sdio_low();
    sclk_high(); half_bit(); sclk_low(); half_bit();
    sdio_low();
    sclk_high();
    (void)sdio_read();
    half_bit(); sclk_low(); half_bit();

    wire_stop();
    usb_transport_irq_unlock();
    if (ack1_out) *ack1_out = ack1;
    (void)ack2;
    return ack1;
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
        wire_delay_ticks(HALF_BIT_TICKS_G1);
        sclk_high(); wire_delay_ticks(HALF_BIT_TICKS_G1);
        sclk_low();
    }
    /* 官方 0x1046c-0x104a4: 100 空时钟后发 STOP (SDIO=0 → SCLK=1 → SDIO=1) */
    wire_delay_ticks(HALF_BIT_TICKS_G1);
    sdio_low();  wire_delay_ticks(HALF_BIT_TICKS_G1);
    sclk_high(); wire_delay_ticks(HALF_BIT_TICKS_G1);
    sdio_high(); wire_delay_ticks(HALF_BIT_TICKS_G1);
}

/* DESIGN_SPEC §0.5 TODO-3 变体魔数判据 (官方 0x3BE0-0x3C16):
 * family ∈ {0x4E, 0x0F, 0x4B, (x&0xDF)==0x0B, 0xC6, (x&0xBF)==0x26} → 0x5AA58401 写 0x7E */
static uint8_t is_variant_magic_family(uint8_t family)
{
    if (family == 0x4Eu || family == 0x0Fu || family == 0x4Bu || family == 0xC6u) return 1u;
    if ((family & 0xDFu) == 0x0Bu) return 1u;
    if ((family & 0xBFu) == 0x26u) return 1u;
    return 0u;
}

int wire_attach_verify_family(uint8_t family)
{
    uint32_t v;
    int attempt;
    uint8_t use_variant = is_variant_magic_family(family);

    wire_pullup_assist(1);                           /* 官方 PC6 第二阶段: 推挽高并保持 */
    g_speed_gear = WIRE_SPD_GEAR1;                   /* 官方: attach 使用默认档 1 */

    for (attempt = 0; attempt < 20; attempt++) {
        if (use_variant) {
            /* 特殊族 (1-wire/变体, 官方 FUN_08003a78) */
            (void)wire_write(LINK_MAGIC1_ADDR, LINK_VARIANT_MAGIC1_VAL, 0);
            (void)wire_write(LINK_MAGIC2_ADDR, LINK_VARIANT_MAGIC2_VAL, 0);
            wire_idle_clocks(100);
            v = 0;
            if (wire_read(LINK_READBACK_ADDR, &v, 0) == WIRE_ACK &&
                (v & 0xFFFF0000uL) == LINK_READBACK_MAGIC) {
                return WIRE_ACK;
            }
        } else {
            /* 标准两线 RVSWD (CH32V20x/V30x, 官方 FUN_080103dc + FUN_08010352):
             * 100 空时钟 + STOP → 写 0x7E=0x5AA50400 → 写 0x7D=0x5AA50400 → 读 DMSTATUS 判低4位==2 */
            wire_idle_clocks(100);
            (void)wire_write(LINK_MAGIC1_ADDR, 0x5AA50400uL, 0);
            (void)wire_write(LINK_MAGIC2_ADDR, 0x5AA50400uL, 0);
            v = 0;
            if (wire_read(DMI_DMSTATUS, &v, 0) == WIRE_ACK &&
                v != 0xFFFFFFFFuL && (v & 0x0FuL) == 0x02uL) {
                (void)wire_write(DMI_DMCONTROL, 0x80000001uL, 0);
                return WIRE_ACK;
            }
        }
        Delay_Ms(1);                                     /* 官方 backoff */
    }
    return WIRE_ERR;
}

int wire_attach_verify(void)
{
    return wire_attach_verify_family(0u);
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

void wire_diag_probe(uint8_t addr, uint8_t out[12])
{
    uint32_t v_rise = 0, v_mid = 0;
    int w1_ack1 = 0, w1_ack2 = 0, w2_ack1 = 0, w2_ack2 = 0;
    uint8_t t1_bits = 0;
    uint8_t ab = (uint8_t)((addr & 0x7Fu) << 1);
    int i;

    g_speed_gear = WIRE_SPD_GEAR1;
    wire_idle_clocks(100);
    w1_ack2 = wire_write(0x7Eu, 0x5AA50400uL, &w1_ack1);
    w2_ack2 = wire_write(0x7Du, 0x5AA50400uL, &w2_ack1);

    usb_transport_irq_lock();
    sdio_output(); sclk_output();
    sclk_high(); sdio_high(); half_bit();
    sdio_low();  half_bit();
    sclk_low();  half_bit();
    send_byte_msb(ab);
    send_bit(even_parity_u8(ab));

    sdio_input(); sdio_high();
    half_bit();
    sclk_high(); if (sdio_read()) t1_bits |= 0x01u; half_bit(); sclk_low(); half_bit();
    sclk_high(); if (sdio_read()) t1_bits |= 0x02u; half_bit(); sclk_low(); half_bit();
    sclk_high(); if (sdio_read()) t1_bits |= 0x04u; half_bit(); sclk_low();
    sdio_low(); sdio_output(); half_bit();
    sclk_high(); if (sdio_read()) t1_bits |= 0x08u; half_bit(); sclk_low();
    sdio_input(); sdio_high(); half_bit();
    sclk_high(); if (sdio_read()) t1_bits |= 0x10u; half_bit(); sclk_low(); half_bit();

    for (i = 0; i < 32; i++) {
        sclk_high();
        v_rise = (v_rise << 1) | (uint32_t)sdio_read();
        wire_delay_ticks(4);
        v_mid  = (v_mid  << 1) | (uint32_t)sdio_read();
        wire_delay_ticks(4);
        sclk_low();
        half_bit();
    }
    (void)recv_bit();
    wire_stop();
    usb_transport_irq_unlock();

    out[0]  = t1_bits;
    out[1]  = (uint8_t)(((w1_ack1 & 1) << 0) | ((w1_ack2 & 1) << 1) |
                        ((w2_ack1 & 1) << 2) | ((w2_ack2 & 1) << 3));
    out[2]  = (uint8_t)((GPIOA_INDR_REG >> SWDIO_BIT) & 1uL);
    out[3]  = (uint8_t)((GPIOA_INDR_REG >> SWCLK_BIT) & 1uL);
    out[4]  = (uint8_t)(v_rise >> 24);
    out[5]  = (uint8_t)(v_rise >> 16);
    out[6]  = (uint8_t)(v_rise >> 8);
    out[7]  = (uint8_t)(v_rise);
    out[8]  = (uint8_t)(v_mid >> 24);
    out[9]  = (uint8_t)(v_mid >> 16);
    out[10] = (uint8_t)(v_mid >> 8);
    out[11] = (uint8_t)(v_mid);
}
