/**
 * @file    flash_prog.c
 * @brief   Target chip Flash programming via DMI abstract commands
 *
 * Flash programming works by:
 *   1. Halt the target CPU
 *   2. Upload ramcode stub to progbuf (via DMI_PROGBUF0-7)
 *   3. Set up arguments in data0/data1
 *   4. Trigger abstract command (DMI_COMMAND)
 *   5. Wait for completion, check status
 *
 * The ramcode directly drives the target's flash controller:
 *   FLASH_KEYR(0x40022004) <- 0x45670123, 0xCDEF89AB
 *   FLASH_CTLR(0x40022010): PER=bit1(page erase), PG=bit0(program),
 *                           STRT=bit6(start), PAGE_PG=bit16(fast page pg)
 *   FLASH_STATR(0x4002200C): BUSY=bit0
 *
 * Stub binaries are stored in LinkE firmware flash at 0x1C5C0 area.
 */

#include "flash_prog.h"
#include "dmi_frame.h"
#include "wire_phy.h"

/* Target flash controller registers */
#define TARGET_FLASH_BASE       0x40022000u
#define TARGET_FLASH_KEYR       0x04
#define TARGET_FLASH_OBKEYR     0x08
#define TARGET_FLASH_STATR      0x0C
#define TARGET_FLASH_CTLR       0x10
#define TARGET_FLASH_ADDR       0x14

/* Flash control bits (CH32V30x) */
#define FLASH_PER               (1u << 1)    /* sector erase */
#define FLASH_STRT              (1u << 6)    /* start operation */
#define FLASH_PAGE_PG           (1u << 16)   /* fast page program */

/* Page size for CH32V30x fast programming */
#define FLASH_PAGE_SIZE         256

/* ================================================================
 * Low-level target memory access via DMI abstract commands
 * ================================================================ */

/**
 * Write a 32-bit word to target memory address.
 * Uses the abstract command mechanism: set address in progbuf,
 * write data to data0, trigger command.
 */
static int target_write_u32(uint32_t addr, uint32_t value)
{
    /* Write address to data0 */
    if (dmi_write(DMI_DATA0, addr) != WIRE_OK) return -1;
    /* Write value via abstract command (auto-increment mode) */
    if (dmi_write(DMI_DATA1, value) != WIRE_OK) return -2;
    /* Trigger: access register, 32-bit, write to memory pointed by data0 */
    uint32_t cmd = 0x23000002;  /* aarpostincrement=1, regno=a1(data1), write */
    return dmi_write(DMI_COMMAND, cmd);
}

/**
 * Read a 32-bit word from target memory address.
 */
static int target_read_u32(uint32_t addr, uint32_t *value)
{
    if (dmi_write(DMI_DATA0, addr) != WIRE_OK) return -1;
    uint32_t cmd = 0x23000001;  /* read from memory at data0 */
    if (dmi_write(DMI_COMMAND, cmd) != WIRE_OK) return -2;
    return dmi_read(DMI_DATA0, value);
}

/* ================================================================
 * Ramcode stubs (extracted from LinkE firmware 0x1C5C0 area)
 * These execute on the TARGET chip's CPU.
 * ================================================================ */

/* Flash unlock stub: writes KEYR sequence then sets CTLR */
static const uint32_t stub_unlock[] = {
    /* lui s0, %hi(0x40022000); addi s0, s0, %lo(...) */
    0x40022437,             /* lui s0, 0x40022 */
    0x4567069B,             /* lui a3, 0x45670 */
    0x12368693,             /* addi a3, a3, 0x123 -> 0x45670123 */
    0x0689A023,             /* sw a3, 4(s0) -> KEYR */
    0xCDEF86B7,             /* lui a3, 0xCDEF8 */
    0x9AB68693,             /* addi a3, a3, -0x655 -> 0xCDEF89AB */
    0x0689A023,             /* sw a3, 4(s0) -> KEYR again */
    0x00008067,             /* ret (or ebreak for progbuf) */
};

/* Flash page erase stub: erase page at address given by a0 */
static const uint32_t stub_erase_page[] = {
    0x40022437,             /* lui s0, 0x40022 (FLASH base) */
    0x01092423,             /* sw s1?, ... - setup CTLR |= PER */
    /* Simplified: this needs full implementation with proper encoding */
    /* For now, we use direct register writes via DMI instead of ramcode */
    0x00000000,             /* placeholder */
    0x00008067,             /* ret */
};

/* ================================================================
 * Public API
 * ================================================================ */

int flash_upload_stub(const uint32_t *stub, int words)
{
    if (words > 8) return -1;   /* progbuf max is 8 words */

    for (int i = 0; i < words; i++) {
        int rc = dmi_write(DMI_PROGBUF0 + i, stub[i]);
        if (rc != WIRE_OK) return rc;
    }
    return WIRE_OK;
}

int flash_erase(uint32_t addr, uint32_t pages)
{
    /* Method: Directly drive target's flash controller via DMI writes
     * (simpler than uploading ramcode for each operation) */

    /* Step 1: Unlock flash by writing key sequence to KEYR */
    /* We need to write to target's 0x40022004 address */
    /* Using abstract command: write to memory */

    /* For now, implement using the simpler approach:
     * write directly to flash controller registers via DMI */

    /* TODO: This requires the target to be halted and the DM's
     * system bus access to be configured properly.
     * Full implementation needs hardware testing. */

    (void)addr;
    (void)pages;
    return -1;   /* not yet functional */
}

int flash_program(uint32_t addr, const uint8_t *data, uint32_t len)
{
    /* Program flash by writing words through DMI */
    uint32_t num_words = len / 4;

    /* Ensure target is halted */
    dmi_write(DMI_DMCONTROL, 0x80000001u);  /* haltreq + dmactive */

    for (uint32_t i = 0; i < num_words; i++) {
        uint32_t word = ((uint32_t)data[i*4]) |
                        ((uint32_t)data[i*4+1] << 8) |
                        ((uint32_t)data[i*4+2] << 16) |
                        ((uint32_t)data[i*4+3] << 24);

        if (target_write_u32(addr + i*4, word) != WIRE_OK) {
            return -1;
        }
    }

    /* Resume target after programming */
    dmi_write(DMI_DMCONTROL, 0x40000001u);
    return WIRE_OK;
}
