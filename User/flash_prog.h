/**
 * @file    flash_prog.h
 * @brief   Phase 2 目标 Flash 烧录流水线 (0x01/0x02/0x03/0x06/0x0A/0x0E) + minichlink ramcode
 */

#ifndef __FLASH_PROG_H__
#define __FLASH_PROG_H__

#include "config.h"

/* 默认目标 SRAM 布局 (与 DESIGN_SPEC §0.5 GetROMRAM 三指针一致, 可由 0x0D-F8..FB 覆盖) */
#define TARGET_SRAM_CODE_DEFAULT    0x20000000uL    /* ramcode 入口 */
#define TARGET_SRAM_BUF_DEFAULT     0x20001000uL    /* 页数据缓冲 (4KB 批处理) */
#define TARGET_RAMCODE_MAX_LEN      512u
#define TARGET_FLASH_PAGE_SIZE      256u
#define TARGET_FLASH_BATCH_SIZE     4096u           /* 16 页/批, 减少 ramcode 启动开销 */

/* 流水线状态 */
typedef enum {
    FLASH_PIPE_IDLE       = 0,
    FLASH_PIPE_RX_RAMCODE = 1,  /* 0x02-05 后等 EP2 OUT 接收主机 ramcode blob */
    FLASH_PIPE_RX_DATA    = 2,  /* 0x02-02/03/04 后等 EP2 OUT 接收烧录数据流 */
    FLASH_PIPE_TX_READ    = 3   /* 0x02-06/0C 后由 EP2 IN 泵出目标内存数据 */
} flash_pipe_state_t;

void    flash_prog_reset(void);
uint8_t flash_prog_is_busy(void);
uint8_t flash_prog_ep2_rx_active(void);
uint8_t flash_prog_ep2_accepts_packet(const uint8_t *buf, uint16_t len);

/* 组 0x01 / 0x0A: 设置写入区域 (family 用于长度对齐, is_short=1 对应 0x0A) */
int     flash_prog_set_region(uint32_t base, uint32_t len, uint8_t family, uint8_t is_short);

/* 组 0x03: 设置读取区域 */
int     flash_prog_set_read_region(uint32_t base, uint32_t len);

/* 组 0x02 子命令 */
int     flash_prog_mass_erase(void);                        /* 0x02-01 */
int     flash_prog_begin_ramcode_rx(void);                  /* 0x02-05 */
int     flash_prog_commit_ramcode(uint8_t family);          /* 0x02-07: 装入目标 SRAM */
int     flash_prog_begin_write(uint8_t family, uint8_t verify); /* 0x02-02/03/04 */
int     flash_prog_begin_read_pump(uint8_t bswap32);        /* 0x02-06(LE)/0C(BE) */

/* EP2 OUT 数据流入口 & 主循环非阻塞轮询 (读内存泵 / 异常恢复) */
void    flash_prog_on_ep2_out(const uint8_t *buf, uint16_t len);
void    flash_prog_poll(void);

/* 组 0x06: 读写保护 (返回 1=保护, 2=未保护, -1=失败) */
int     flash_prog_check_rdp(void);                         /* 0x06-01 */
int     flash_prog_disable_rdp(void);                       /* 0x06-02 */
int     flash_prog_enable_rdp(void);                        /* 0x06-03 */
int     flash_prog_check_rdp_ex(uint8_t *status_out);       /* 0x06-04 */

/* 组 0x0D-05 / 0x0D-18: 修改目标芯片 Option Bytes USER[7:6] / USER[7:5] (SRAM_CODE_MODE) */
int     flash_prog_set_rom_ram(uint8_t mode, uint8_t is_new_3bit);

/* 组 0x0E: DisableDebug */
int     flash_prog_disable_debug(void);

/* 诊断查询 */
uint8_t flash_prog_last_error(void);

#endif /* __FLASH_PROG_H__ */
