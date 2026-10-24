# WinUSB 迁移设计文档

> 分支: `feature/custom-iap-winUSB`
> 日期: 2026-05-20
> 版本: RevB

> ⚠️ **2026-10-24 存档标记**：本文早于双配置 USB 发现（第三轮 D16）。官方实为 cfg1 复合 + cfg2 原生 vendor 双配置，且 WinUSB 走 **MS OS 2.0 描述符**（官方固件 0x1C878 起，"WINUSB" Registry Property）。现状与编码约束以 `DESIGN_SPEC.md` §0/§0.5 为准，本文仅存档。

---

## 一、背景

RevA 通过 CH375 USB 桥接芯片通信，PC 侧依赖第三方 DLL（CH375DLL64.dll）。该 DLL 有 VID/PID 字节交换 bug、线程不安全、ReadData 偶尔卡死等问题。

改为 WinUSB 后，Windows 内置驱动接管，扔掉 DLL，PC 侧用 WinUsb API 直接操作 Bulk 端点。

## 二、方案：MS OS 1.0 (WCID 1.0)

选择 MS OS 1.0 而非 2.0 的原因：

| | MS OS 1.0 | MS OS 2.0 |
|---|---|---|
| 需要 BOS 描述符 | 否 | 是 |
| USBFS 当前 BOS 框架 | N/A | 不存在 |
| USBHS BOS 状态 | N/A | 显式禁用 (line 417) |
| Windows 兼容性 | Vista~11 | 8.1+ |
| CH32 社区先例 | 有 | 未知 |
| 代码增量 | ~127 行 | ~250+ 行 |

WCID 1.0 只需要 String Descriptor + Vendor Request，两个驱动都有现成的空壳分发框架。

### 工作原理

```
1. Windows 获取字符串描述符 index 0xEE → 解析到签名 "MSFT100" + bMS_VendorCode=0x01
2. Windows 发 vendor request: bmReqType=0xC1, bReq=0x01, wIndex=0x0004
   → 设备返回 Compat ID Descriptor (40B), 声明 "WINUSB" 兼容 ID
3. Windows 发 vendor request: bmReqType=0xC1, bReq=0x01, wIndex=0x0005
   → 设备返回 Properties Descriptor (142B), 包含 DeviceInterfaceGUID
4. Windows 自动加载 WinUsb.sys, 设备管理器显示 "WinUSB 设备"
```

## 三、MCU 侧改动

### 3.1 修改文件

| 文件 | 改动说明 |
|------|---------|
| `User/wch_usbd_drv/ch32v30x_usbhs_device.c` | bcdUSB → 0x0200，新增 3 个 WCID 描述符，String 分发加 0xEE，Vendor 分发加 0x01 |
| `User/wch_usbd_drv/ch32v30x_usbfs_device.c` | 同上对称修改 |

### 3.2 描述符改动

**bcdUSB**: `0x0110` → `0x0200`（声明 USB 2.0）

**新增描述符数组**（均为 static const，避免链接冲突）：

| 描述符 | 大小 | 用途 |
|--------|------|------|
| `MyOSStringDesc` | 18B | String index 0xEE, 签名 "MSFT100", bMS_VendorCode=0x01 |
| `MyWinUSB_CompatID` | 40B | Extended Compat ID, 声明兼容 ID 为 "WINUSB" |
| `MyWinUSB_Properties` | 142B | Extended Properties, 写入 DeviceInterfaceGUID 注册表 |

### 3.3 未改动

- EP2 端点配置：Bulk IN (0x82) + Bulk OUT (0x02), 64B MPS — 不变
- 配置描述符 Interface Class = 0xFF (Vendor Specific) — 不变
- IAP 协议层 (`iap.c` / `iap.h`)：命令码 0x80~0x84, 64B 包格式 — 不变
- `main.c` 启动流程：USB 初始化 — 不变

### 3.4 固件体积

| | RevA | RevB | 增量 |
|---|---|---|---|
| text | 6776B | 7308B | +532B |
| data | 64B | 64B | 0 |
| bss | 3196B | 3196B | 0 |

增量均为新增的 WCID 描述符数组（静态数据）。

## 四、PC 侧改动（后续）

MCU 端改完后，PC 端替换底层通信调用：

| RevA (CH375) | RevB (WinUSB) |
|---|---|
| `CH375OpenDevice(i)` | `SetupDi` → `CreateFile` → `WinUsb_Initialize` |
| `CH375WriteData(idx, buf, len)` | `WinUsb_WritePipe(h, 0x02, buf, len, ...)` |
| `CH375ReadData(idx, buf, len)` | `WinUsb_ReadPipe(h, 0x82, buf, len, ...)` |
| `CH375CloseDevice(i)` | `WinUsb_Free` + `CloseHandle` |

上层 IAP 协议函数（`SendCommandAndCheck`, `SendProgramData`, `SendVerifyCommand`, `SendEndCommand`）完全不变。

## 五、验证结果

```
设备管理器: "WinUSB 设备"
VID/PID:    4348/55E0
InstanceId: USB\VID_4348&PID_55E0\7&248FD05&0&3
状态:       OK, 正常工作
```

## 六、调试注意事项

1. **Windows 设备缓存**：Windows 根据 VID/PID/bcdDevice 缓存驱动绑定。开发中更改描述符后，需清理注册表 `HKCU\Software\Microsoft\Windows\CurrentVersion\...` 或使用 USB Oblivion 工具，否则 Windows 可能沿用旧驱动的缓存配置
2. **bcdDevice 调试技巧**：开发时递增 `bcdDevice` 号，Windows 会将其视为新设备重新走描述符协商
3. **USBFS EP0 多包限制**：USBFS vendor request 当前不支持跨包续传（Properties 描述符 142B > EP0 64B），但 Compat ID (40B) 完全兼容。Windows 获取 Properties 时若截断可能不写入注册表 GUID，但不影响驱动绑定。USBHS 无此限制
