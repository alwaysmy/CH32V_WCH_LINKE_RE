# WCH-LinkE 复现固件 — 设计规范

> 项目: CH32V_WCH_LINKE_RE
> MCU: CH32V307VCT6
> 最后更新: 2026-07-20

---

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
14 组命令 (0x01-0xFF)，完整映射见 `kimi_workspace/fw_cmd/03_command_map.md`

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
