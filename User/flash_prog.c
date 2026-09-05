/**
 * @file    flash_prog.c
 * @brief   目标 Flash 编程 — Phase 2 占位
 *
 * 旧版此文件含臆造的 progbuf stub 指令 (其中 sw 指令编码错误, 2026-09-06
 * 审查确认) 与无出处的抽象命令字, 已全部删除。真机路径按官方下载机制实现:
 *   1. EP1 0x01 SetWriteMemoryRegion 定区域 (对齐规则见命令映射表组 0x01)
 *   2. EP1 0x02-02/03/04 WriteFlash(+Verify): ramcode blob 经 DMI 写目标 SRAM
 *   3. a0 位掩码驱动 (1 解锁/2 擦/8 编程/16 校验), FLASH_KEYR=0x40022004
 * ramcode blob: kimi_workspace\minichlink\ 已提取 (v1/v2 与官方 446B 族6 blob
 * 同程序不同版本), 从那里搬运, 不手写指令。
 */

#include "flash_prog.h"

int flash_prog_not_ready(void)
{
    return -1;
}
