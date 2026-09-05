/**
 * @file    flash_prog.h
 * @brief   目标 Flash 编程 — Phase 2 (ramcode 路径)
 */

#ifndef __FLASH_PROG_H__
#define __FLASH_PROG_H__

#include "config.h"

/* Phase 2: 官方下载 = ramcode 下发目标 SRAM (0x20001000) 执行,
 * 参数 a0=操作掩码 (1 解锁/2 擦/8 编程/16 校验)。
 * ramcode blob 来源: kimi_workspace\minichlink\ (v1=464B / v2=416B)
 * 或官方固件 flash 表 0x1C5F0-0x1C730。EP1 命令 0x01/0x02 族驱动。
 * 当前留空接口, 防止臆造指令编码 (旧版 stub 含错误编码已删除)。 */

int flash_prog_not_ready(void);

#endif
