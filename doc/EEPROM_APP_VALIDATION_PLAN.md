# EEPROM 应用加载监测 & CLI 完善 — 设计规划

> 分支: `feature/eeprom-app-validation`
> 日期: 2026-05-06
> 上位机项目: `D:\MyProjects\EmoeR_D\EmoeDAQ\2_PC_APPS\WCH_IAP_TOOL`

---

## 一、背景

当前 IAP 引导加载程序仅靠 Flash 中一个 32-bit 魔法值 (`0x5aa55aa5` at `0x08077FFC`) 判断应用是否有效。没有 CRC 校验和，也没有利用 CH32V30x 的 BKP 后备寄存器。如果 Flash 部分损坏、写入中断或发生比特翻转，引导加载程序仍会跳转到损坏的应用，导致设备变砖。

同时，上位机 CLI 工具功能不完整：硬编码文件路径、无退出码、阻塞式等待按键、无可配置参数，无法用于自动化脚本或 agent 调用。

---

## 二、固件侧 — BKP 寄存器应用验证方案

### 2.1 方案选择

CH32V30x 没有物理 EEPROM，备选方案：

| 方案 | 容量 | 写寿命 | VBAT保持 | 适合度 |
|------|------|--------|----------|--------|
| BKP 后备寄存器 (TAMP->BKP0..BKP41) | 42×16bit = 42字节 | 无限 | ✅ | **最佳** |
| Flash 模拟 EEPROM | 可变 | ~10K次 | ✅ | 过度设计 |
| RTC 备份 RAM | 依赖型号 | 无限 | ✅ | 容量不定 |

**选择 BKP 寄存器**：容量足够存储 CRC32 + 版本 + 尺寸信息，VBAT 域不受主电源掉电影响，无需擦除/写入 Flash。

### 2.2 BKP 寄存器分配 (42 × 16-bit)

```
BKP0  [15:0]  : APP_Valid_Flag_L   (0xA5A5 = 有效低16位)
BKP1  [15:0]  : APP_Valid_Flag_H   (0x5AA5 = 有效高16位)
BKP2  [15:0]  : APP_CRC32[15:0]
BKP3  [15:0]  : APP_CRC32[31:16]
BKP4  [15:0]  : APP_Size_KB[15:0]       (应用大小, KB单位)
BKP5  [15:0]  : APP_Version_Major
BKP6  [15:0]  : APP_Version_Minor
BKP7  [15:0]  : APP_Boot_Count[15:0]    (启动计数, 可选)
BKP8  [15:0]  : APP_Boot_Count[31:16]
BKP9  [15:0]  : IAP_Status              (0=空闲, 1=编程中, 2=验证中, 3=完成)
BKP10 [15:0]  : Reserved
```

### 2.3 启动流程改进

```
上电/复位
  ├─ 按键按下? ──────────> 强制 IAP 模式 (BKP 标记 IAP_Status = 1)
  ├─ Flash 为空? ───────> IAP 模式
  ├─ BKP IAP_Status == 完成?
  │   ├─ 否 (正在编程/验证中) ──> IAP 模式 (上次未完成, 不安全)
  │   └─ 是
  │       ├─ 读取 BKP 中的 CRC32
  │       ├─ 硬件 CRC 计算 Flash 中 APP 区域 CRC
  │       ├─ CRC 匹配? ──> 增加启动计数, 跳转 APP
  │       └─ CRC 不匹配 ──> IAP 模式 (应用已损坏)
```

### 2.4 IAP 命令改进

- `CMD_IAP_ERASE (0x81)` → 初始化 BKP: `IAP_Status = 1` (编程中)
- `CMD_IAP_PROM (0x80)` → 不变
- `CMD_IAP_VERIFY (0x82)` → 验证完成后: `IAP_Status = 2` (验证中)
- `CMD_IAP_END (0x83)` → **新增**:
  1. 硬件 CRC 计算整个 APP 区
  2. 写入 BKP: CRC32, 大小, IAP_Status = 3 (完成)
  3. 写 BKP 有效标志
  4. 擦除 CalAddr (保持兼容)

### 2.5 新增协议命令

```c
#define CMD_IAP_GET_INFO    0x85  // 查询 IAP 状态信息
#define CMD_IAP_GET_CRC     0x86  // 查询 APP CRC32

// 响应格式 (CMD_IAP_GET_INFO):
// Byte 0: IAP_Status
// Byte 1: APP_Major
// Byte 2: APP_Minor
// Byte 3-4: APP_Size_KB (u16 LE)
// Byte 5-8: APP_CRC32 (u32 LE)
// Byte 9-10: Boot_Count (u16 LE)
```

### 2.6 实现文件

| 文件 | 改动 |
|------|------|
| `User/iap.h` | 新增 BKP 地址宏、命令定义 |
| `User/iap.c` | CMD_IAP_END 增加 CRC 计算和 BKP 写入 |
| `User/main.c` | 改进启动决策，加入 CRC 校验 |
| `User/bkp_valid.c` (新) | BKP 读写、CRC 比较逻辑 |
| `User/bkp_valid.h` (新) | BKP 相关声明 |
| `Peripheral/src/ch32v30x_crc.c` | 启用硬件 CRC |

### 2.7 兼容性

- BKP 寄存器初始值为 0 (VBAT 上电时 BKP 域复位为 0)
- 首次使用: BKP 全 0, 不匹配有效标志 → 进入 IAP 模式 (符合预期)
- CalAddr 机制保留不变, 向下兼容

---

## 三、上位机侧 — CLI 完善计划

### 3.1 目标

使 CLI 工具可被脚本/agent 可靠调用，支持自动化下载流程。

### 3.2 命令行接口设计

```
WCHIAPToolCLI.exe [options]

Options:
  --file, -f <path>       要下载的固件文件 (.hex 或 .bin)
  --device, -d <index>    设备索引 (默认: 0 自动选择第一个)
  --vid <hex>             过滤 VID (默认: 4348)
  --pid <hex>             过滤 PID (默认: 55E0)
  --quiet, -q             静默模式, 仅输出最终结果
  --json                  以 JSON 格式输出结果
  --no-wait               完成后不等待按键
  --skip-verify           跳过验证步骤
  --timeout <ms>          操作超时 (默认: 30000ms)
  --info                  仅查询设备信息 (不下载)

Exit Codes:
  0  成功
  1  一般错误
  2  未找到设备
  3  文件错误 (不存在/格式无效)
  4  擦除失败
  5  编程失败
  6  验证失败
  7  超时

JSON Output Mode (--json):
{
  "success": true/false,
  "exit_code": 0,
  "message": "...",
  "device": { "index": 0, "vid": "4348", "pid": "55E0" },
  "file": { "path": "...", "size": 12345 },
  "timing": { "erase_ms": 100, "program_ms": 2000, "verify_ms": 1500, "total_ms": 3600 },
  "error": null
}
```

### 3.3 实现改动

| 文件 | 改动 |
|------|------|
| `WCHIAPToolCLI/Program.cs` | 重写 Main: 参数解析, 退出码, JSON输出, 新增命令 |
| `WCHIAPToolCLI/Args.cs` (新) | 命令行参数解析 |
| `WCHIAPToolCLI/WchIapProtocol.cs` (新) | 从 GUI 提取共享协议逻辑 |
| `WCHIAPToolCLI/DeviceManager.cs` (新) | 设备扫描/选择 + VID/PID 过滤 + 备选解析 |

### 3.4 向后兼容

- 无参数运行时保持当前行为 (加载默认 hex)
- `--test-hex`、`--compare-bin` 保留
- `--no-wait` 默认 false (保持交互式行为)

---

## 四、实施顺序

### Phase 1: CLI 完善 (先做, 便于后续调试固件)

1. 添加命令行参数解析
2. 实现退出码
3. 添加 `--quiet` / `--json` / `--no-wait`
4. 添加 VID/PID 过滤设备选择
5. 提取共享协议代码

### Phase 2: 固件 BKP 验证

1. 实现 BKP 读写模块
2. 启用硬件 CRC
3. 改进启动决策流程
4. 改进 CMD_IAP_END
5. 添加 CMD_IAP_GET_INFO / CMD_IAP_GET_CRC

### Phase 3: 联调与测试

1. CLI + 固件联调
2. 异常场景测试 (中途断电、CRC不匹配、VBAT掉电)
3. 回归测试 (旧版 IAP 工具兼容性)
