/**
 * @file    cmd_parser.h
 * @brief   EP1 vendor 命令解析 (81/82 协议) — 官方 McuCompilerDll 兼容
 *
 * 帧格式: 请求 `81 <组> <len> <子> [参数]`, 应答 `82 <组> ...`, 一问一答。
 * 未命中命令统一回 4 字节 `82 81 01 FF` (官方 0x12D76 行为)。
 * 行为依据: kimi_workspace\fw_cmd\命令映射表.md (逐条反汇编确证)。
 */

#ifndef __CMD_PARSER_H__
#define __CMD_PARSER_H__

#include "config.h"

void cmd_parser_process(uint8_t *req, uint8_t len);

/* 会话状态 (对应官方 state 块字段, 命名对齐命令映射表) */
typedef struct {
    uint8_t  chip_family;        /* state[0x13] — 0x0C/0x11 写入的族号 */
    uint32_t region_base;        /* state[0x48] — 0x01/0x03/0x0A 写入 */
    uint32_t region_len;         /* state[0x4C] */
    uint32_t buf_ram0;           /* state[0x54] — 0x0D-02/F8 目标 RAM 缓冲映射 */
    uint32_t buf_ram1;           /* state[0x58] — FB */
    uint32_t buf_ram2;           /* state[0x5C] — FA */
    uint32_t buf_ram3;           /* state[0x60] — F9 */
    uint8_t  clear_flash_para;   /* gp-0x7a3 — 0x0D-FC 断电擦除延时参数 */
    uint8_t  hw_variant;         /* gp-0x7ca: 0=LinkE(变体字0x02) 非0=变体0x12 */
    uint8_t  sdi_fwd;            /* gp-0x794 — SDI 打印转发使能 */
    uint8_t  line_mode;          /* gp-0x79c — 0x0D-EE 02/03 (1线/2线标记) */
    uint8_t  session_open;       /* 0x0D-01 置 0, attach 置 1 */
    uint8_t  mcu_cfg[7];         /* 0x06-04 扩展保护/配置字节缓存 */
} cmd_session_t;

extern cmd_session_t g_sess;

/* vendor 应答端点选择: 1=EP1 IN (原生配置 cfg2, 官方 DLL 路径)
 *                     3=EP3 IN (复合配置 cfg1, WinUSB IF0 路径)
 * 由 main 按请求到达的端点设置 */
extern uint8_t g_vendor_resp_ep;

#endif
