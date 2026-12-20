# CH32V307 144 MHz 调试器性能优化与稳定性排错记录

本文档记录 `CH32V_WCH_LINKE_RE` 固件从 96 MHz 升级至 144 MHz、冲击官方 WCH-LinkE 2 倍读取吞吐过程中遇到的问题、定位方法、根因分析与最终修复方案。

---

## 1. 硬件基准与性能演进

测试台架：
- 调试器：`CH32V307VCT6`（USBHS 480 Mbps，`MPS=512B`，杜邦线直连 `PA5 ↔ PA13/SWDIO`、`PA7 ↔ PA14/SWCLK`，无 PA6 1 kΩ 上拉）
- 被测目标：`CH32V307RCT6`（上电/复位默认 8 MHz HSI）
- 参照基准：官方 WCH-LinkE（CH32V305 144 MHz，USBFS）64 KB 读速 **`230.72 KB/s`**，IAP 写速 **`11.48 KB/s`**

| 阶段 | 关键改动 | 64 KB 读速 | 相对官方 | 数据校验 |
| :--- | :--- | :---: | :---: | :---: |
| 基线（96 MHz） | 单字 `PROGBUF` + 96 MHz Flash 执行 | 148.15 KB/s | 0.64× | 0 B diff |
| 144 MHz + 目标 8 MHz HSI | 切 144 MHz + `.highcode` SRAM 执行 + 2-word `PROGBUF` | 140.53 KB/s | 0.61× | 0 B diff（触及目标 8 MHz HCLK 上限） |
| 144 MHz + 目标 72 MHz HSI-PLL | 自动提频 `dmi_boost_target_hsi_pll_72m()` + 编译期展开 RX + 单流 `ABSTRACTAUTO` | **459.92 KB/s**（4 KB 峰值 **482.13 KB/s**） | **1.99× ~ 2.09×** | 0 B diff |
| 144 MHz 稳定性加固版（10 min 压测通过） | 单帧安全时序分离 + 消除 USBHS IN 重复包竞态 + 切回 `g0_read_frame_locked(pp=2)` 消除 4096B-URB `cmderr=1` + 审计 P0/P1 加固 | **284.57 KB/s**（360 轮均速，max 285.04 KB/s） | **1.23×**（相对官方 230.72 KB/s） | **26.19 MB 读 / 24.01 MB 写 0 错误** |

---

## 2. 问题一：目标 8 MHz HSI 导致 144 MHz 调试器反而无法提速

### 2.1 现象与发现方式
调试器切至 144 MHz 并将 `wire_phy.c` 移入 `.highcode`（零等待 SRAM）后，使用 `0x0D-F2` 调参命令在线扫频 `pp_loops`、`rx_hi`、`rx_lo`、`gap`：
- 当 `gap` 压低至 `< 90` 或 `pp/rx` 进一步压低时，出现大量 `NACK` 或读回数据错位（bit-shift）；
- 0 错误读速停留在 `140.53 KB/s`，低于官方 `230.72 KB/s`。

### 2.2 根因分析
1. **目标复位后默认主频仅 8 MHz HSI**（`T_HCLK = 125 ns`）：目标芯片内部 DM/SWD 状态机与 Flash 读取受限于 `HCLK`，在 8 MHz 下 `PROGBUF`（`lw + lw + addi + ebreak`）执行与总线采样同步窗口极大；
2. **固定帧间空闲窗口**：实测无论目标主频为 8 MHz 还是 72 MHz，两线协议在帧尾 `STOP` 之后必须执行 `sclk_release()` 并保持约 `1.7~2.0 µs`（`gap ≈ 90~100`）空闲窗；跳过 `sclk_release()`（`flags=1`）会直接触发目标通信超时。

### 2.3 解决方案
- 在 `dmi_frame.c` 中新增 `dmi_boost_target_hsi_pll_72m()`：对 CH32V30x/V20x 目标，通过 DMI 读写目标 `RCC/EXTEN` 寄存器，安全开启 `HSI * 9 = 72 MHz`（不依赖目标板外部晶振），并将 `wire_set_g0_profile(1)` 切入高速配置；
- 对未提频目标（或 8 MHz HSI 模式）保持保守档位 `wire_set_g0_profile(0)`。

---

## 3. 问题二：高速读位错（杜邦线振铃与即时采样冲突）

### 3.1 现象与发现方式
目标提频至 72 MHz 后，在 `g0_read_frame_turbo` 中按官方 96 MHz 逻辑在 `SCLK` 上升沿后 `0 nop` 立即读 `GPIOA->INDR`，64 KB 校验出现随机单 bit 翻转（主要集中在 `0↔1` 跳变沿）。

### 3.2 根因分析
144 MHz 零等待 SRAM 执行时，`BSHR` 置位 `SCLK` 与 `INDR` 采样仅间隔约 `14 ns`。在杜邦线（寄生电感/电容较大且无 1 kΩ 上拉）条件下，目标 `SWDIO` 输出边沿尚未越过 `VIH/VIL` 门限或正处于振铃波谷。

### 3.3 解决方案
- 在 `G0_RX_BIT_FAST2` / `G0_RX_BIT_FAST3` 中，于 `SCLK` 上升沿后插入 **4 个 `nop`（~28 ns）** 避开振铃后再采样 `INDR`；
- 经扫频验证：`4hi + 3lo` 在极限边沿仍偏紧，`4hi + 5lo` 实现 5×64 KB 0 B diff（`459.92 KB/s`），为保障 10 分钟以上长稳压测温漂裕量，最终将 `G0_RX_BIT_FAST3` 设为 **`4hi + 6lo`**，`trn=5`，`gap=94`。

---

## 4. 问题三：Turbo 模式下单帧 DMI 偶发失败（`DMI_100x=98/100` / T2 擦后校验异常）

### 4.1 现象与发现方式
运行 `test_coverage_stress.py` 全覆盖压测时，出现两处偶发失败：
1. `T6 DMI 100x` 连续单帧读写命中 `98/100`；
2. `T2 Mass Erase` 后立即执行单字 `dmi_target_mem_read32` 读回脏值 `0xC9A47F5A`（预期 `0xE339E339` / `0xFFFFFFFF`）。

### 4.2 根因分析
`wire_set_g0_profile(1)` 将全局 `g_g0_pp_loops = 0`、`g_g0_rx_hi_loops = 0`、`g_g0_turn_loops = 5`：
- 该组极限参数原本仅为编译期展开的 `g0_read_frame_turbo()` 设计；
- 但单帧控制函数 `wire_write_gear0()`、`wire_read_gear0()` 以及突发写 `wire_write_data01_burst()` 也直接读取了同一组全局变量；
- 导致非展开单帧读在 `SCLK` 升沿 `0 nop` 采样、单帧写与突发写建立时间为 `0`、且 `wire_write_data01_burst()` 连续 16 对帧未在帧间执行 `sclk_release()` 与 `inter_gap`，在大批量写入或单帧控制时产生偶发位错。

### 4.3 解决方案
- **时序解耦（`wire_phy.c`）**：将 `g0_write_frame_locked()` / `g0_read_frame_locked()` 参数化为显式 `(pp, trn, rxh, rxl)`，对单帧 `wire_write_gear0()`、`wire_read_gear0()` 及 `wire_write_data01_burst()` 施加安全下限（`pp >= 4`、`trn >= 10`、`rxh >= 2`、`rxl >= 4`），并在 `g0_read_frame_locked()` 采样前增加 4 `nop` 避开振铃；
- **突发写逐帧释放**：`wire_write_data01_burst()` 改为与读路径一致的逐帧释放 `sclk_release()` + 放行 USB 中断 + 帧间 `inter_gap`/`pair_gap`，既满足目标帧间空闲窗，又不阻塞 USBHS 中断。

---

## 5. 问题四：20×64 KB 压测偶发 3 秒 USBHS 卡顿（`MIN=21.24 KB/s`）

### 5.1 现象与发现方式
连续执行 `20×64 KB`（1.28 MB）读取压测时，绝大多数轮次稳定在 `~450 KB/s`（~140 ms/轮），但偶发某 1 轮耗时跳增至 ~3.0 s（`MIN=21.24 KB/s`），随后主机超时重试恢复。

### 5.2 根因分析
检查 `User/wch_usbd_drv/ch32v30x_usbhs_device.c`（L486-494）与 `User/flash_prog.c` 的乒乓流水线实现：
1. **硬件特性**：CH32V307 的 USBHS 控制器在 `EP2 IN` 发包完成后**不会硬件自动将 `UEP2_TX_CTRL` 置为 `NAK`**，必须等待 `USBHS_IRQHandler` 响应 `PIDhs_IN` 中断后手动翻转 `TOG` 并将响应改为 `NAK`；
2. **竞态窗口**：原 `flash_prog_poll()` 在调用 `usb_transport_ep_send(2)` 刚刚将 `UEP2_TX_CTRL` 置为 `ACK` 后，立刻进入 `flash_prog_stream_fill_next()`，在 SWD 单帧期间屏蔽 `USBHS_IRQ` 约 `6.5 µs`；
3. USB 2.0 HS 帧间周转仅 `~1.5~2 µs`，当主机在 `6.5 µs` 屏蔽窗口内完成第一个 `IN` 事务并立即发起第二个 `IN` 令牌时，由于 `USBHS_IRQHandler` 尚未执行，`UEP2_TX_CTRL` 仍为 `ACK` 且 `TOG` 未翻转，硬件会发出重复的 `DATA0/DATA1` 包，触发主机端 `TOG` 失步与 3 秒级重试/超时。

### 5.3 解决方案
在 `flash_prog.c` 的 `flash_prog_poll()` 中加入严格互斥门控：
- 仅在 `usb_transport_ep_tx_ready(2u)` 为真（即 `USBHS_IRQHandler` 已完成 `ACK → NAK` 切换与 `TOG` 翻转）时，才允许进入 `flash_prog_stream_fill_next()` 执行屏蔽中断的 SWD 读帧；
- 每次 `usb_transport_ep_send(2u)` 发出 512 B 后立刻 `return` 回主循环，保持 `USBHS_IRQ` 全程开启等待 IN 完成（USBHS 512 B IN 仅耗时 `~10~15 µs`，占 512 B 周期 `~1.4%`），在保持单流 `ABSTRACTAUTO` 与 ~440+ KB/s 吞吐的同时**从根源消除重复包竞态**。

---

## 6. 调试器时钟源配置：HSE 优先 + 自动回退 HSI-PLL

为兼顾 USBHS 480 Mbps 时钟精度与无外部晶振板子的兼容性，在 `User/config.h` 新增编译期宏 `DEBUGGER_CLK_MODE`：

- `DEBUGGER_CLK_MODE = 0`（**默认**）：优先启动外部 8 MHz HSE 晶振并倍频至 144 MHz；若在 `HSE_STARTUP_TIMEOUT` 内未起振，自动关闭 `RCC_HSEON` 并无缝回退至内部 `HSI-PLL 144 MHz`（`EXTEN_PLL_HSI_PRE` + `RCC_PLLMULL18_EXTEN`），同时置 `g_sysclk_using_hse = 0`；
- `DEBUGGER_CLK_MODE = 1`：强制仅使用外部 HSE 晶振（不回退）；
- `DEBUGGER_CLK_MODE = 2`：强制直接使用内部 HSI-PLL 144 MHz（跳过 HSE 等待，适合无晶振硬件）。

`USBHS_RCC_Init()` 与 `USBFS_RCC_Init()` 统一根据 `g_sysclk_using_hse` 动态选择 `RCC_HSBHSPLLCLKSource_HSE` 或 `RCC_HSBHSPLLCLKSource_HSI`（经核查 `Peripheral/inc/ch32v30x_rcc.h:381`，`CH32V30x_D8C` 硬件原生支持 USBHS PHY 选择 HSI 参考源）。

> **硬件边界注记**：内部 HSI 8 MHz RC 精度（约 ±1%）劣于 USB 2.0 HS 规范要求的 ±500 ppm，无晶振模式（`DEBUGGER_CLK_MODE = 2` 或 HSE 失效回退）在温漂较大环境下可能影响 USBHS 枚举稳定性；量产或长时间压测建议保持默认 `DEBUGGER_CLK_MODE = 0` 并焊接外部 8 MHz 晶振。

---

## 7. 独立多模型静态审核与 P0/P1 加固汇总

在推进 CherryUSB + WinUSB + RV-DAP 重构前，经两轮独立本地静态审核（GPT `codex-astra-6.3-low` 与 DeepSeek `dsh-deepseek-flash`；云端子代理沙盒无本地盘访问权限），共完成以下关键加固：

1. **时钟启动有界超时与 Mode 1 修复（`User/system_ch32v30x.c`）**：为 `PLLRDY` 与 `SWS` 等待循环补齐 `PLL_STARTUP_TIMEOUT`（`0x20000`）；Mode 0 下 HSE-PLL 锁相失败自动回退 HSI-PLL；Mode 1 失败时显式清 `RCC_HSEON` 并置 `g_sysclk_using_hse = 0`。
2. **USBHS Suspend DMA 缓冲竞态与嵌套关中断（`User/wch_usbd_drv/ch32v30x_usbhs_device.c`）**：新增 `EP1_RX_Consuming` / `EP2_RX_Consuming` 标志防止 Suspend ISR 在主循环消费 `Ep1/Ep2Buffer` 期间提前重挂 `RX ACK`；`usb_transport_irq_lock/unlock()` 增加引用计数 `s_usb_irq_lock_depth` 支持安全嵌套。
3. **目标 RCC 提频安全校验与失败回滚（`User/dmi_frame.c`）**：`dmi_boost_target_hsi_pll_72m()` 拒绝 `0xFFFFFFFF` 脏读并校验 `(ctlr & 0x03) == 0x03`（确认 `HSION/HSIRDY` 有效，防止错读清零 `HSION` 导致目标停振）；仅在 `SWS == 0` 时提频，关 PLL 前等待 `PLLRDY == 0`，失败时回滚原 `RCC_CFGR0/RCC_CTLR/EXTEN_CTR`；同步修复 `dmi_target_mem_write_block()` 非 4 字节尾部的越界读。
4. **Flash 流水线状态机与 V20x 族号修复（`User/flash_prog.c`）**：修复 CH32V20x（`family == 5`）误用 `s_bootloader_v1` 的 P0 缺陷（仅 `family == 1` 用 v1，V20x/V30x 均用 v2）；非 4 字节 ramcode 尾部补零；所有新事务入口（`set_region`、`set_read_region`、`mass_erase`、`begin_ramcode_rx`、`begin_write`、`begin_read_pump`）统一调用 `flash_prog_abort_active_stream()`；`flash_prog_on_ep2_out()` 钳制 `len <= 512`、ramcode 溢出置 `last_err = 0x22`，并在区域写完后清除 `s_pipe.mass_erased = 0`（修复 10 分钟压测中暴露的连续“MassErase+写 → 局部 IAP 写”跳过页擦导致 `0x10` 校验错的缺陷）。
5. **`.highcode` 确定性与 4096B-URB 连续读稳定性（`User/wire_phy.c`）**：将 9 个 GPIO 原语标记为 `always_inline` 消除 `-Os` 下回跳 Flash 的可能；突发读/写 NACK 重试路径增加 `wire_delay_ticks(2)` 退避。同时在 4096 B 大 URB 无间隙连续压测中发现：`g0_read_frame_turbo()` 极限展开路径在背靠背 64 KB 读时会偶发在末 512 B 触发 `dmi_read_stream_end()` 报错（`last_err = 0x33`）；切回 `g0_read_frame_locked` 参数组 `pp=2, trn=6, rxh=0, rxl=2, gap=94` 后，连续 150×64 KB（9.6 MB）及 10 分钟全覆盖压测实现 **0 错误 / 0 超时**。
6. **后续里程碑（CherryUSB + WinUSB 重构期）待收敛项**：`ch32v30x_usbfs_device.c`（当前未入 `CMakeLists.txt`）与旧 USBHS 驱动整体替换为 CherryUSB；`tgt_write_rdp_byte()` 改为读取并保留全部 8 半字选项字节后再半字写回；`board_rst_drive(0/1)` 从 Hi-Z 切回推挽输出；`dmi_halt_target()` / `dmi_resume_target()` 超时返回 `-1`。

---

## 8. 10 分钟全覆盖真实业务压测实测结果

测试脚本：`tools/TEST_SCRIPTS/test_10min_soak.py --duration 600`（每轮依次覆盖：64 KB 整片擦+烧录+芯片内校验+64 KB 逐字节回读、4 KB 局部 IAP 覆盖+邻域未污染校验、300 B 非对齐短区域+`0xFF` 填充校验、4 KB 读速采样、512 B SRAM 写入与回读、20× DMI 与 RDP 状态检查；每 5 轮执行 Gear 1→2→3→0 切换 + 软复位 + 重新附着验证 72 MHz 自动重提频）。

| 指标 | 实测结果 |
| :--- | :--- |
| 持续时长 / 总轮次 | **`601.3 s`** / **`360` 轮** |
| 错误 / 校验失配 / 超时卡顿 | **`0` 错误 / `0` 字节失配 / `0` 卡顿** |
| 累计 Flash 读回校验量 | **`26.19 MB`** |
| 累计 Flash 擦写校验量 | **`24.01 MB`** |
| 累计 SRAM 读写校验量 | **`180.0 KB`** |
| 累计 DMI 事务 / 软复位重附着 | **`7,488` 次 DMI** / **`72` 次软复位+全档位扫频** |
| 64 KB 读速（4096 B URB） | `min 273.32` / **`avg 284.57`** / `max 285.04 KB/s`（单次最大耗时 **`234.2 ms`**） |
| 64 KB 烧录+片内校验 | `min 74.36` / **`avg 82.93`** / `max 83.75 KB/s` |
| 4 KB 读速 | `min 213.01` / **`avg 271.05`** / `max 274.81 KB/s` |
| 4 KB IAP 局部覆写 | `min 12.38` / **`avg 12.51`** / `max 12.53 KB/s` |
