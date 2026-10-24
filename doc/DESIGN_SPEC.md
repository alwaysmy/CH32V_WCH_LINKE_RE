# WCH-LinkE 复现固件 — 设计规范

> 项目: CH32V_WCH_LINKE_RE
> MCU: CH32V307VCT6
> 最后更新: 2026-10-24（第四轮 leanrea 核验: §0 内存访问双路线重述为 Access Register 裁决;
> 2026-09-06 接手合并版, 本文以下"最后更新 2026-07-20"的章节为历史记录,
> 与定稿冲突处以本块为准）

## 0. 2026-09-06 接手合并定稿（权威, 覆盖下文旧章节）

- **物理层**: 全部重写为官方协议逐拍复刻（依据 kimi 规格书 + 09-06 二进制裁决,
  见 ..\..\re\reviews\handover_review_20260906\README.md §3）。帧 = START(读写变体) | {addr[6:0],RW}+偶校验
  | TURN1(5拍,拍2采样ACK) | 32bit+校验 | TURN2 | STOP, MSB 优先, NACK 原帧重发 201 次。
  旧文"一次 DMI 操作 = 两次 wire_xfer"、"无 START/STOP/校验"均为废弃结论。
- **引脚**: PA5=SCLK, PA7=SDIO(两线+单线复用), PA6=1K 上拉辅助 (SPI 兼容排针)。
  RST 默认 PC8 宏可改 (config.h)。
- **时序**: TIM2/TIM3/TIM4 统一 1 tick=1.125us (PSC=SystemCoreClock*9/8e6-1, 96MHz→107);
  速度档 1/2/3 = 8/4/1 拍半位 + 0=nop; 单线槽表 ARR 4/9/2/48/0 与官方等宽。
- **USB**: USBHS 控制器, HS PHY + FS 模式 (CONTROL=DMA|BUSY|FULL_SPEED, 官方同款), VID 1A86/PID 8012。
  **双配置** (09-06 独立逆向发现): cfg1=复合 WinUSB+CDC (DAP 应答走 EP3 IN),
  cfg2=原生 vendor (EP1 OUT/IN 命令应答, EP2 OUT/IN 数据流, proto 0x55)——
  官方 McuCompilerDll/minichlink 走 cfg2, 驱动已含两份描述符并按索引分发;
  EP1 OUT 由 main 任务 1a 消费并重挂载 RX。
- **EP1 命令**: 对齐官方 McuCompilerDll — 0x08 应答 9B `82 08 06 <echo> <BE32> <dmistat>`;
  默认应答 4B `82 81 01 FF`; 0x0D-01 `82 0d 04 02 16 <var> 00`; attach=0x11(20B)。
  烧录流水线 (0x01/0x02/0x03/0x06/0x0A/0x0E) 为 Phase 2 占位, ramcode 从 minichlink blob 搬运。
- **已知未验证项 (上板必查)**: ① 目标内存访问 —— **2026-10-24 第四轮裁决** (leanrea-verify_20261024.md):
  官方家族 0x220/0x221/0x230/0x231|X 实为**标准 Access Register 命令** (cmdtype=0, lui 装载
  0x00220xxx…0x00231xxx, 旧注 ×0x100 笔误): 0x220=读CSR, 0x221=读GPR(regno 0x1000+),
  0x230=写CSR, 0x231=写GPR (bit16=write, bit12=GPR 基址; 0x47A6 簇即写 GPR x10-x15)。
  官方固件**无任何** 0x02xxxxxx (Access Memory) 命令字 → 官方内存读写疑全部经 **GPR+ramcode**
  (flash 区 ~50 个 0x231 调用点即 ramcode 驱动流水线)。自研内存访问双路线改为:
  spec 0x02200000/0x02220000 (OpenOCD wlink 旁证) vs ramcode 路线, 上板 A/B;
  ② 目标 ChipID 地址 0x1FFFF704
  (参照值 0x30700528); ③ 单线 PWM 极性; ④ 读路径采样点 (g_wire_sample_phase 默认 0=升沿)。
- ** bring-up 参照**: attach 读回 0x7D 高16位==0x5AA5 (60 次重试); dmstatus 官方真值 0x382
  (demo_81x08 实测, 此前 V307 自研引擎读垃圾数据即为未达此值)。
- **Phase 2 TODO** (09-06 排查记录): ① 0x0D-04 GetROMRAM 应答应为 8B (现 4B);
  ② `82 55 15 xx` 异步通知 (vendor proto=0x55 呼应); ③ 特定族变体魔数 0x5AA58401/403 @0x3C16;
  ④ DAP SWJ_Pins(0x10)/TransferAbort(0x07) 补 no-op; ⑤ EP2 OUT bulk 数据流 (cfg2 下载通道)。
- **工具链**: MounRiver GCC12 (riscv-wch-elf-), cygwin make; `cmake -B build -G "Unix Makefiles" && cmake --build build`。
  当前 15.7KB text / 2.8KB bss, 零警告。

## 0.5 2026-10-24 第五轮静态收口（详见 ..\..\re\reviews\handover_review_20260906\static-closure_usb-hang_20261024.md）

- **官方 USB 卡死成因（逆向定位, 复现固件必须规避）**:
  ① 主循环 0x08002456 无超时自旋等 ISR 置 gp-0x7c0（= 等 EP0 vendor 请求字节, 在 ISR
  12 项跳转表 @0x1C49C 的 handler 里置位）——主机侧丢一次请求即永久锁死, 设备在线但
  全端点失联; ② 默认中断向量 = `c.j $` 自死循环, 一次野中断全机挂死; ③ ISR 上下文
  直接改写接收缓冲指针 gp-0x6d4（IAP 切换路径 0x2C5A）, 有竞态窗口。
  **规避约束**: 所有等待加 TIM 超时 / 默认 IRQ = mret / ISR 先写标志后清 INT_FG /
  总线 reset 事件复位全部等待标志 / 不在 ISR 改跨上下文指针。
- **ChipID 地址改判**: 官方读 **0x1FFFF300**（×5 处）+ 0x1FFFF000/0x1FFFF01A/0x1FFFF00F/0x1FFFEF86;
  0x1FFFF704/0x1FFFF7E8 固件中不存在 → 上板清单②核对目标改为 0x1FFFF300。
- **变体魔数判据（TODO-3 落地）**: 族字节 ∈ {0x4E, 0x0F, 0x4B, (x&0xDF)==0x0B, 0xC6, (x&0xBF)==0x26}
  → 0x5AA58401 写 reg 0x7E; 否则 0x5AA58403 写 reg 0x7D（0x3BE0-0x3C16, capstone 实证）。
- **GetROMRAM（TODO-1 落地）**: 应答 8B（state[0x16]=8 @0x13FF2）, 载荷三指针
  0x20000000/0x20001000/0x20003000。
- **官方命令族再强化**: 0x47A6 = GPR 参数装载器（jal 0x8142 写 GPR 原语, a0=0xA..0xF 装载
  目标 a0-a5 后执行）——官方"内存"操作 = Access Register(GPR) + 目标侧执行, progbuf 等价;
  全镜像无 0x02xxxxxx 命令字。A/B: spec Access Memory vs GPR 装载两路线。
- **新勘误**: 根文档 §5.2 "Config Byte @0x400230C0-FF" 为基址错误——vendor 0x81-0x84 实为
  EP1_TX/RX、EP4_TX、EP3_TX 流控（0=ACK,2=NAK,3=STALL,bit3=TOG）。
- **TIM8 PSC=17 未证实**（APP 无 sh→0x40013428 写入）[unknown], 上板实测。
- **v2 忙标志映射**: TX 占用 gp-0x7c7(EP1)/-0x7c6(EP2)/-0x7c5(EP3); EP0 状态 -0x7c8/-0x7c9;
  线模式 -0x7c2; 主机请求字节 -0x7c0/-0x7c1。ISR 全量反汇编存档 ..\..\tools\TEST_SCRIPTS\re_usb_isr.txt。
- **Phase 2 资产就位**: 烧录流程参照已 vendor 至 `..\..\refs\oss_refs\ch32v003fun\minichlink\`
  (ch5xx.c/chips.c)。官方固件内**无独立 ramcode blob 数据岛**——官方用 GPR 装载器以
  立即数推目标侧代码; 自研流水线可走 minichlink 式 blob 或同款 GPR 装载。
- **WinUSB 认证**: 官方走 MS OS 2.0 描述符集 (@0x1C878, 含 WINUSB Registry Property)——
  复现固件需在 BOS 提供同款, 否则 Windows 不免驱。

---

> ⚠️ **以下 §1-§6 为 2026-07-20 历史稿，仅存档**。§2（单配置 USB）、§3（"单线待实现"、TIM2 7ticks@48MHz）、§4（EP1 待实现）、§5（文件结构）均已被 §0/§0.5 取代——**编码时勿引用 §2-§5 的数值**，引脚表（§1）仍有效。

## 1. 引脚分配

| 信号 | 引脚 | GPIO | 说明 |
|------|------|------|------|
| SWDIO | **PA7** | GPIOA.7 | 两线数据 / 单线数据 |
| SWCLK | **PA5** | GPIOA.5 | 两线时钟 |
| 单线 PWM | PA7 | TIM3_CH2 | 单线 DMA 驱动 (AF push-pull) |
| USB DM | PB6 | - | USBHS D- |
| USB DP | PB7 | - | USBHS D+ |

## 2. USB 设备

| 属性 | 值 |
|------|-----|
| VID | 0x1A86 (WCH) |
| PID | 0x8012 (WCH-LinkE USB2) |
| bcdUSB | 2.00 |
| 接口 | 3 (WinUSB + CDC Data + CDC Comm) |
| bMaxPower | 500mA |

**端点分配**:
| 端点 | 方向 | 接口 | 用途 |
|------|------|------|------|
| EP0 | IN/OUT | - | 控制传输 |
| EP1 IN (0x81) | IN | IF1 CDC Data | 虚拟串口 → 主机 |
| EP2 OUT (0x02) | OUT | IF0 WinUSB | CMSIS-DAP / 厂商命令 |
| EP2 IN (0x82) | IN | IF0 WinUSB | CMSIS-DAP 响应 |
| EP3 OUT (0x03) | OUT | IF1 CDC Data | 主机 → 虚拟串口 |
| EP3 IN (0x83) | IN | IF0 WinUSB | CMSIS-DAP 响应 |
| EP4 IN (0x84) | IN | IF2 CDC Comm | 串口状态通知 |

## 3. 物理层协议

### 两线模式 (SWD-like)
- **一次 wire_xfer() 调用** = 发送 32bit+parity → 接收 32bit+parity
- **一次 DMI 操作** = 两次 wire_xfer() (地址段 + 数据段)
- 时序: 4 相 bit-bang (Set SWDIO → Set SWCLK → Clear SWDIO → Clear SWCLK)
- 定时器: TIM2, PSC=0, 7 ticks/phase ≈ 146ns @48MHz

### 单线模式 (WCH_SDIO/SDI, 待实现)
- 原版 LinkE: PA9 (TIM1_CH2 PWM), DMA_CH5 → TIM1_ARR, 槽帧(读12/写45/续写37)
- 本设计: PA7 (TIM3_CH2 PWM), DMA_CH3 → TIM3_ARR
- 参考: 原版 sub_341A

## 4. USB 通信协议

### 会话模型 (参考 McuCompilerDll_使用指南.md)
```
EnumLink → SetLinkIndex → OpenDevice → SetTargetChip
→ GetDeviceVersion → SetChipType(attach) → 功能调用 → CloseDevice
```

### EP1 命令 (81/82 协议，待实现)
14 组命令 (0x01-0xFF)，完整映射见 `../../re/protocol_specs/fw_cmd/03_command_map.md`

## 5. 固件结构

```
User/
├── main.c              — Phase 1 测试入口 (USB + 两线 dmstatus)
├── config.h/c          — 引脚定义、TIM2 初始化
├── wire_phy.h/c        — 两线 bit-bang (对标 sub_5A60 SWD 路径)
├── dmi_frame.h/c       — DMI 寄存器访问层
├── (dma_phy.c)         — 单线 DMA 驱动 (待实现)
├── (cmd_parser.c)      — EP1 命令解析器 (待实现)
├── (usb_handler.c)     — USB 中断 + 主循环 (待实现)
└── (sdi_printf.c)      — SDI 转发 (待实现)
```

## 6. 变更记录

| 日期 | 变更 |
|------|------|
| 07-20 | **协议确认**： wire 格式 = {cmd[6:0], parity} 8-bit MSB first; 魔术字 cmd=0x7E/0x7D; op byte 不上总线 |
| 07-20 | **wire_phy 重写**： 批量方向切换， 8bit addr + parity → turnaround → ACK(3bit) → data phase |
| 07-20 | 引脚从 PA3/PB1 改为 PA7/PA5, 单线 PWM 改为 TIM3_CH2 |
| 07-20 | 物理层协议修正: 32位传输/调用, 非 7 独立字节 (codex 审核) |
| 07-20 | USB 描述符更新为 WCH-LinkE (VID=1A86/PID=0x8012, 3 接口) |
| 07-20 | 添加 CDC 类请求处理 + EP3/EP4 ISR (对照官方 CompositeKM) |
| 07-20 | 全部文件转 UTF-8 编码 |
| 07-20 | 初始框架: USBHS + 两线引擎, Flash 11.4KB / RAM 2.7KB |
