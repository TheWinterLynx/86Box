/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          Emulation of the C&T CS8233 PEAK/386 AT chipset, principally the
 *          82C311 CPU/cache/DRAM-controller functions used by the HP Vectra
 *          386/25 D2360 system board.
 */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include <86box/86box.h>
#include <86box/device.h>
#include <86box/io.h>
#include <86box/mem.h>
#include <86box/chipset.h>
#include "cpu.h"

/*
 * Scope of this implementation
 * ----------------------------
 * The physical CS8233 is a three-chip set (82C311, 82C315 and 82C316).  86Box
 * already supplies the common AT DMA, PIC, PIT, RTC and keyboard-controller
 * devices, so this file models the chipset-visible behaviour required by the
 * D2360 BIOS instead of duplicating those generic devices.
 *
 * Implemented 82C311-visible functions are:
 *   - indexed configuration registers at ports 22h/23h;
 *   - 80000h-FFFFFh local/external memory decoding and BIOS shadowing;
 *   - direct diagnostic access to the external cache SRAM;
 *   - the two-way cache-directory diagnostic interface;
 *   - operational directory fills for cacheable conventional-memory reads;
 *   - cache enable/disable timing state; and
 *   - HP's observed slow/fast effective-CPU-clock selection through REG07.
 *
 * HP-only resources, such as the D2360 status latch and proprietary CMOS
 * fields, live in hpvectra386.c.  Fast Gate A20 is intentionally not connected
 * here because the precise register-level behaviour used by this board has not
 * been established from the available documentation.
 */

/* Fixed implementation limits and HP-observed timing values. */
#define CS8233_SRAM_MAX_SIZE       0x20000U
#define CS8233_DIRECTORY_ENTRIES   512U
#define CS8233_CACHE_LOW_LIMIT      0x80000U
#define CS8233_SLOW_CLOCK_HZ         8000000U

/*
 * Complete mutable state of one CS8233 instance.  The register array keeps
 * programmable and read-back values, while explicit fields represent state
 * that cannot be reconstructed from the register image alone.
 */
typedef struct cs8233_t {
    /* Current 22h index and the 256-byte indexed-register backing store. */
    uint8_t index;
    uint8_t regs[256];

    /* Direct cache-SRAM diagnostic window selected by REG20/REG24. */

    mem_mapping_t sram_mapping;
    uint8_t       cache_sram[CS8233_SRAM_MAX_SIZE];
    uint32_t      sram_window_base;
    uint32_t      sram_size;

    /*
     * The 82C311 exposes its two-way cache directory through REG21/22/23/25.
     * Each of the 512 entries has two tag bytes and two valid-field bytes per
     * set, plus one LRU byte shared by both sets.
     */
    uint8_t directory_tag[2][CS8233_DIRECTORY_ENTRIES][2];
    uint8_t directory_valid[2][CS8233_DIRECTORY_ENTRIES][2];
    uint8_t directory_lru[CS8233_DIRECTORY_ENTRIES];

    /*
     * Operational cache observer. It does not emulate cache timing or data
     * SRAM; it routes cacheable low-memory accesses through handlers so the
     * directory/tag state is updated exactly as the POST expects.
     */
    mem_mapping_t cache_low_mapping;
    uint32_t      cache_low_size;
    uint8_t       cache_low_enabled;

    /*
     * REG0E and REG0F must not be applied from their zero-filled backing
     * storage before the BIOS has actually programmed them. Doing so would
     * expose uninitialised shadow RAM over the ROM currently executing.
     * Bit 0 tracks REG0E, bit 1 tracks REG0F.
     */
    uint8_t upper_map_written;

    /*
     * HP uses undocumented REG07.bit3 as a slow/fast clock selector while
     * benchmarking the external cache. The physical/configured CPU remains
     * the 386DX/25; only its effective execution clock changes to 8 MHz.
     */
    uint8_t cpu_clock_slow;
} cs8233_t;

/* 82C311 indexed-register numbers used by this implementation. */
#define CS8233_REG_VERSION       0x04
#define CS8233_REG_BUS_CLOCK     0x07
#define CS8233_REG_IDENT         0x08
#define CS8233_REG_LOW_BOOT      0x09
#define CS8233_REG_MAP_800_9FF   0x0c
#define CS8233_REG_MAP_A00_BFF   0x0d
#define CS8233_REG_MAP_C00_DFF   0x0e
#define CS8233_REG_MAP_E00_FFF   0x0f
#define CS8233_REG_CACHE_CTRL    0x20
#define CS8233_REG_DIR_CTRL_I    0x21
#define CS8233_REG_DIR_ADDR      0x22
#define CS8233_REG_DIR_DATA      0x23
#define CS8233_REG_SRAM_CONFIG   0x24
#define CS8233_REG_DIR_CTRL_II   0x25
#define CS8233_REG_ERR_ADDR_MSB  0x28
#define CS8233_REG_ERR_ADDR_LSB  0x29
#define CS8233_REG_MISC          0x2b
#define CS8233_REG_NC_BLOCK0_LO  0x30
#define CS8233_REG_NC_BLOCK3_HI  0x37
#define CS8233_REG_NC_HIGH_01    0x38
#define CS8233_REG_NC_HIGH_23    0x39

/* Undocumented HP use: one selects slow clock, zero selects normal clock. */
#define CS8233_REG07_SLOW_CLOCK  0x08

/* Read-only/status encodings returned by selected registers. */
#define CS8233_VERSION_311C      0x80
#define CS8233_80387_PRESENT     0x10
#define CS8233_IDENT_ALWAYS_ONE  0x01
#define CS8233_MISC_80387        0x01

/* REG20 cache-control and REG24 SRAM-size fields. */
#define CS8233_CACHE_ENABLE      0x80
#define CS8233_CACHE_FREEZE      0x20
#define CS8233_CACHE_DIRECT_SRAM 0x10
#define CS8233_CACHE_FLUSH_N     0x04
#define CS8233_SRAM_SIZE_128K    0x10
#define CS8233_SRAM_SIZE_64K     0x20

/* REG21/REG25 cache-directory diagnostic-selection fields. */
#define CS8233_DIR_ACCESS_ENABLE 0x80
#define CS8233_DIR_ADDR_BIT_8    0x40
#define CS8233_DIR_TAG_SELECT    0x38
#define CS8233_DIR_VALID_SET1    0x18
#define CS8233_DIR_VALID_SET0    0x06
#define CS8233_DIR_LRU_SELECT    0x01

#define CS8233_DIR_BYTE_LOW      0
#define CS8233_DIR_BYTE_HIGH     1

/*
 * Report whether the configured 386DX has its supported Intel 80387
 * coprocessor.  REG07.bit4 and REG2B.bit0 are status reflections, not ordinary
 * writable storage, so both register paths derive their value from fpu_type.
 */
static int
cs8233_has_80387(void)
{
    /* On a 386DX machine the supported external Intel coprocessor is 80387. */
    return fpu_type == FPU_387;
}

/* Decode the external cache-SRAM size selected by REG24. */
static uint32_t
cs8233_sram_configured_size(const cs8233_t *dev)
{
    const uint8_t config = dev->regs[CS8233_REG_SRAM_CONFIG];

    /* REG24 bit 4 selects 128 KB, bit 5 selects 64 KB; neither means 32 KB. */
    if (config & CS8233_SRAM_SIZE_128K)
        return 0x20000U;
    if (config & CS8233_SRAM_SIZE_64K)
        return 0x10000U;
    return 0x08000U;
}

/*
 * Translate a guest address in the direct-access window to cache-SRAM backing.
 * The power-of-two mask reproduces the natural aliasing of incompletely decoded
 * SRAM address lines.
 */
static uint32_t
cs8233_sram_offset(const cs8233_t *dev, uint32_t addr)
{
    /* The backing sizes are powers of two. The mask also models SRAM aliasing. */
    return (addr - dev->sram_window_base) & (dev->sram_size - 1U);
}

/*
 * Direct-SRAM memory callbacks.  The byte callback performs the actual backing
 * access; wider callbacks compose/decompose little-endian values through it so
 * accesses crossing an alias boundary behave consistently.
 */
static uint8_t
cs8233_sram_readb(uint32_t addr, void *priv)
{
    cs8233_t *dev = (cs8233_t *) priv;

    return dev->cache_sram[cs8233_sram_offset(dev, addr)];
}

static uint16_t
cs8233_sram_readw(uint32_t addr, void *priv)
{
    return (uint16_t) cs8233_sram_readb(addr, priv) |
           ((uint16_t) cs8233_sram_readb(addr + 1U, priv) << 8);
}

static uint32_t
cs8233_sram_readl(uint32_t addr, void *priv)
{
    return (uint32_t) cs8233_sram_readb(addr, priv) |
           ((uint32_t) cs8233_sram_readb(addr + 1U, priv) << 8) |
           ((uint32_t) cs8233_sram_readb(addr + 2U, priv) << 16) |
           ((uint32_t) cs8233_sram_readb(addr + 3U, priv) << 24);
}

static void
cs8233_sram_writeb(uint32_t addr, uint8_t val, void *priv)
{
    cs8233_t *dev = (cs8233_t *) priv;

    dev->cache_sram[cs8233_sram_offset(dev, addr)] = val;
}

static void
cs8233_sram_writew(uint32_t addr, uint16_t val, void *priv)
{
    cs8233_sram_writeb(addr, (uint8_t) val, priv);
    cs8233_sram_writeb(addr + 1U, (uint8_t) (val >> 8), priv);
}

static void
cs8233_sram_writel(uint32_t addr, uint32_t val, void *priv)
{
    cs8233_sram_writeb(addr, (uint8_t) val, priv);
    cs8233_sram_writeb(addr + 1U, (uint8_t) (val >> 8), priv);
    cs8233_sram_writeb(addr + 2U, (uint8_t) (val >> 16), priv);
    cs8233_sram_writeb(addr + 3U, (uint8_t) (val >> 24), priv);
}

/*
 * Rebuild the diagnostic SRAM mapping after REG20 or REG24 changes.  The old
 * mapping is disabled first, then REG24 supplies the 64 KB-aligned base and the
 * configured SRAM size.  Disabling direct access removes the window entirely.
 */
static void
cs8233_rethink_direct_sram(cs8233_t *dev)
{
    const uint8_t direct_enabled =
        !!(dev->regs[CS8233_REG_CACHE_CTRL] & CS8233_CACHE_DIRECT_SRAM);

    /* Remove the previous window before changing its address or size. */
    mem_mapping_disable(&dev->sram_mapping);
    dev->sram_window_base = 0;
    dev->sram_size        = 0;

    if (direct_enabled) {
        dev->sram_window_base =
            (uint32_t) (dev->regs[CS8233_REG_SRAM_CONFIG] & 0x0fU) << 16;
        dev->sram_size = cs8233_sram_configured_size(dev);

        mem_mapping_set_addr(&dev->sram_mapping,
                             dev->sram_window_base,
                             dev->sram_size);
    }

    flushmmucache_nopc();
}

/* Apply REG0C/REG0D local-memory enables for 80000h-BFFFFh. */
static void
cs8233_rethink_800k_bfff_maps(const cs8233_t *dev)
{
    /*
     * REG0C controls 080000h-09FFFFh and REG0D controls 0A0000h-0BFFFFh.
     * Each bit controls one 16 KB block, bit 0 being the lowest block:
     *   0 = system-board/local memory enabled
     *   1 = I/O channel; local memory disabled
     */
    for (uint8_t block = 0; block < 16; block++) {
        const uint8_t reg_index =
            (uint8_t) (CS8233_REG_MAP_800_9FF + (block >> 3));
        const uint8_t reg_bit = (uint8_t) (1U << (block & 7));
        const uint32_t addr = 0x80000U + ((uint32_t) block << 14);

        if (dev->regs[reg_index] & reg_bit)
            mem_set_mem_state(addr, 0x4000U,
                              MEM_READ_EXTERNAL | MEM_WRITE_EXTERNAL);
        else
            mem_set_mem_state(addr, 0x4000U,
                              MEM_READ_INTERNAL | MEM_WRITE_INTERNAL);
    }

    flushmmucache_nopc();
}

/* Convert REG0E or REG0F to its bit in upper_map_written. */
static uint8_t
cs8233_upper_map_written_bit(uint8_t reg_index)
{
    return (uint8_t) (1U << (reg_index - CS8233_REG_MAP_C00_DFF));
}

/*
 * Apply one upper-memory map register to its eight 16 KB blocks.  This routine
 * combines REG0E/REG0F's local-memory enable with REG09's ROM-read and
 * RAM-write-protection controls, producing the four shadowing states used by
 * the D2360 POST.
 */
static void
cs8233_apply_upper_map_register(const cs8233_t *dev, uint8_t reg_index)
{
    const uint8_t first_block =
        (uint8_t) ((reg_index - CS8233_REG_MAP_C00_DFF) << 3);

    /*
     * REG0E controls C0000h-DFFFFh and REG0F controls E0000h-FFFFFh.
     * Each bit controls one 16 KB block:
     *
     *   map bit = 1: local DRAM disabled; use the external/ROM mapping.
     *   map bit = 0: local DRAM enabled; REG09 chooses read and write paths.
     *
     * The HP BIOS sequence establishes the effective REG09 semantics:
     *
     *   low bit  = 1: read ROM/external; 0: read local shadow RAM.
     *   high bit = 0: write local RAM;    1: protect RAM from writes.
     *
     * The BIOS first executes from its 1000h copy. With REG0F=0Fh it then
     * clears REG09.bit0 so F0000h becomes readable and writable shadow RAM
     * for the destructive RAM test and the subsequent BIOS copy.
     */
    for (uint8_t bit = 0; bit < 8; bit++) {
        const uint8_t block = (uint8_t) (first_block + bit);
        const uint32_t addr = 0xc0000U + ((uint32_t) block << 14);

        if (dev->regs[reg_index] & (1U << bit)) {
            mem_set_mem_state(addr, 0x4000U,
                              MEM_READ_EXTANY | MEM_WRITE_EXTANY);
        } else {
            const uint8_t region =
                (uint8_t) ((addr - 0xc0000U) >> 16);
            const uint8_t boot_bit = (uint8_t) (3U - region);
            const uint8_t rom_enabled =
                (dev->regs[CS8233_REG_LOW_BOOT] >> boot_bit) & 1U;
            const uint8_t ram_read_only =
                (dev->regs[CS8233_REG_LOW_BOOT] >> (boot_bit + 4U)) & 1U;
            const int read_state =
                rom_enabled ? MEM_READ_EXTANY : MEM_READ_INTERNAL;
            const int write_state =
                ram_read_only ? MEM_WRITE_EXTANY : MEM_WRITE_INTERNAL;

            mem_set_mem_state(addr, 0x4000U,
                              read_state | write_state);
        }
    }
}

/*
 * Re-evaluate only the upper-memory regions affected by a register write.
 * REG0E/REG0F are not applied until the BIOS explicitly writes them; this guard
 * prevents the zero-initialized register image from hiding the reset ROM.
 */
static void
cs8233_rethink_shadow_maps(cs8233_t *dev, uint8_t changed_index)
{
    if ((changed_index == CS8233_REG_MAP_C00_DFF) ||
        (changed_index == CS8233_REG_MAP_E00_FFF)) {
        dev->upper_map_written |=
            cs8233_upper_map_written_bit(changed_index);
        cs8233_apply_upper_map_register(dev, changed_index);
    } else if (changed_index == CS8233_REG_LOW_BOOT) {
        if (dev->upper_map_written &
            cs8233_upper_map_written_bit(CS8233_REG_MAP_C00_DFF))
            cs8233_apply_upper_map_register(dev,
                                            CS8233_REG_MAP_C00_DFF);

        if (dev->upper_map_written &
            cs8233_upper_map_written_bit(CS8233_REG_MAP_E00_FFF))
            cs8233_apply_upper_map_register(dev,
                                            CS8233_REG_MAP_E00_FFF);
    }

    /* REG09/REG0E/REG0F can change the source of instruction fetches. */
    flushmmucache();
}

/* Build the 9-bit directory entry number from REG22 and REG21.bit6. */
static uint16_t
cs8233_directory_index(const cs8233_t *dev)
{
    return (uint16_t) dev->regs[CS8233_REG_DIR_ADDR] |
           ((dev->regs[CS8233_REG_DIR_CTRL_I] & CS8233_DIR_ADDR_BIT_8)
                ? 0x100U
                : 0x000U);
}

/*
 * Resolve the REG21/REG25 diagnostic multiplexers to one byte in the emulated
 * directory.  NULL means that no tag, valid or LRU field is selected and REG23
 * behaves as its ordinary backing register.
 */
static uint8_t *
cs8233_directory_selected_field(cs8233_t *dev)
{
    const uint16_t entry = cs8233_directory_index(dev);
    const uint8_t tag_select =
        (dev->regs[CS8233_REG_DIR_CTRL_I] & CS8233_DIR_TAG_SELECT) >> 3;
    const uint8_t valid_set1 =
        (dev->regs[CS8233_REG_DIR_CTRL_II] & CS8233_DIR_VALID_SET1) >> 3;
    const uint8_t valid_set0 =
        (dev->regs[CS8233_REG_DIR_CTRL_II] & CS8233_DIR_VALID_SET0) >> 1;

    /*
     * REG21 S2:S0:
     *   100 set 0 high tag byte, 101 set 0 low tag byte,
     *   110 set 1 high tag byte, 111 set 1 low tag byte.
     */
    if (tag_select >= 4) {
        const uint8_t set = (tag_select >= 6) ? 1 : 0;
        const uint8_t byte =
            (tag_select & 1) ? CS8233_DIR_BYTE_LOW : CS8233_DIR_BYTE_HIGH;

        return &dev->directory_tag[set][entry][byte];
    }

    /*
     * REG25 bits 4:3 select the set 1 valid field and bits 2:1 select
     * the set 0 valid field. In each pair, 10 means high byte and
     * 11 means low byte.
     */
    if (valid_set1 >= 2) {
        const uint8_t byte =
            (valid_set1 & 1) ? CS8233_DIR_BYTE_LOW : CS8233_DIR_BYTE_HIGH;

        return &dev->directory_valid[1][entry][byte];
    }

    if (valid_set0 >= 2) {
        const uint8_t byte =
            (valid_set0 & 1) ? CS8233_DIR_BYTE_LOW : CS8233_DIR_BYTE_HIGH;

        return &dev->directory_valid[0][entry][byte];
    }

    if (dev->regs[CS8233_REG_DIR_CTRL_II] & CS8233_DIR_LRU_SELECT)
        return &dev->directory_lru[entry];

    return NULL;
}

/* Read REG23, redirecting it to the selected directory byte when enabled. */
static uint8_t
cs8233_directory_read(cs8233_t *dev)
{
    const uint8_t *field;

    if (!(dev->regs[CS8233_REG_DIR_CTRL_I] & CS8233_DIR_ACCESS_ENABLE))
        return dev->regs[CS8233_REG_DIR_DATA];

    field = cs8233_directory_selected_field(dev);
    return (field != NULL) ? *field : dev->regs[CS8233_REG_DIR_DATA];
}

/* Write REG23 and, in diagnostic mode, the selected directory byte. */
static void
cs8233_directory_write(cs8233_t *dev, uint8_t val)
{
    uint8_t *field;

    dev->regs[CS8233_REG_DIR_DATA] = val;

    if (!(dev->regs[CS8233_REG_DIR_CTRL_I] & CS8233_DIR_ACCESS_ENABLE))
        return;

    field = cs8233_directory_selected_field(dev);
    if (field != NULL)
        *field = val;
}

/* Little-endian helpers for the two-byte tag and valid fields. */
static uint16_t
cs8233_directory_get_tag(const cs8233_t *dev, uint8_t set, uint16_t entry)
{
    return (uint16_t) dev->directory_tag[set][entry][CS8233_DIR_BYTE_LOW] |
           ((uint16_t) dev->directory_tag[set][entry][CS8233_DIR_BYTE_HIGH] << 8);
}

/* Store a two-byte tag in little-endian directory order. */
static void
cs8233_directory_set_tag(cs8233_t *dev, uint8_t set, uint16_t entry,
                         uint16_t tag)
{
    dev->directory_tag[set][entry][CS8233_DIR_BYTE_LOW] = (uint8_t) tag;
    dev->directory_tag[set][entry][CS8233_DIR_BYTE_HIGH] =
        (uint8_t) (tag >> 8);
}

/* Read the 16 subline-valid bits for one set and directory entry. */
static uint16_t
cs8233_directory_get_valid(const cs8233_t *dev, uint8_t set, uint16_t entry)
{
    return (uint16_t) dev->directory_valid[set][entry][CS8233_DIR_BYTE_LOW] |
           ((uint16_t) dev->directory_valid[set][entry][CS8233_DIR_BYTE_HIGH] << 8);
}

/* Store the 16 subline-valid bits for one set and directory entry. */
static void
cs8233_directory_set_valid(cs8233_t *dev, uint8_t set, uint16_t entry,
                           uint16_t valid)
{
    dev->directory_valid[set][entry][CS8233_DIR_BYTE_LOW] = (uint8_t) valid;
    dev->directory_valid[set][entry][CS8233_DIR_BYTE_HIGH] =
        (uint8_t) (valid >> 8);
}

/*
 * Invalidate every cached subline and reset replacement history.  Tags may be
 * left intact because a zero valid field makes them unreachable.
 */
static void
cs8233_directory_invalidate(cs8233_t *dev)
{
    memset(dev->directory_valid, 0, sizeof(dev->directory_valid));
    memset(dev->directory_lru, 0, sizeof(dev->directory_lru));
}

/* Return nonzero when an address falls inside any enabled exclusion block. */
static int
cs8233_address_is_noncacheable(const cs8233_t *dev, uint32_t addr)
{
    for (uint8_t block = 0; block < 4; block++) {
        const uint8_t low_reg =
            (uint8_t) (CS8233_REG_NC_BLOCK0_LO + (block << 1));
        const uint8_t size_code = dev->regs[low_reg + 1] & 0x0fU;

        if (size_code != 0) {
            const uint8_t high_reg =
                (block < 2) ? CS8233_REG_NC_HIGH_01 : CS8233_REG_NC_HIGH_23;
            const uint8_t shift = (block & 1) ? 0 : 3;
            const uint32_t base =
                ((uint32_t) ((dev->regs[high_reg] >> shift) & 0x07U) << 24) |
                ((uint32_t) dev->regs[low_reg] << 16) |
                ((uint32_t) (dev->regs[low_reg + 1] & 0xf0U) << 8);
            const uint32_t size = 1U << (size_code + 11);

            if ((addr >= base) && ((addr - base) < size))
                return 1;
        }
    }

    return 0;
}

/* Select the directory row using the address-bit assignment for the cache size. */
static uint16_t
cs8233_cache_entry(const cs8233_t *dev, uint32_t addr)
{
    const uint8_t config = dev->regs[CS8233_REG_SRAM_CONFIG];

    if (config & CS8233_SRAM_SIZE_128K)
        return (uint16_t) ((addr >> 7) & 0x1ffU);

    if (config & CS8233_SRAM_SIZE_64K)
        return (uint16_t) ((addr >> 6) & 0x1ffU);

    return (uint16_t) ((addr >> 6) & 0x0ffU);
}

/* Build the normalized A14:A26 directory tag for the configured cache size. */
static uint16_t
cs8233_cache_tag(const cs8233_t *dev, uint32_t addr)
{
    uint16_t tag = (uint16_t) ((addr >> 14) & 0x1fffU);
    const uint8_t config = dev->regs[CS8233_REG_SRAM_CONFIG];

    /*
     * The physical directory always stores A14:A26. For 64 KB cache A14 is
     * part of the index and is ignored in the tag; for 128 KB A14:A15 are
     * ignored.
     */
    if (config & CS8233_SRAM_SIZE_128K)
        tag &= (uint16_t) ~0x0003U;
    else if (config & CS8233_SRAM_SIZE_64K)
        tag &= (uint16_t) ~0x0001U;

    return tag;
}

/* Select the valid-bit position for the addressed four- or eight-byte subline. */
static uint8_t
cs8233_cache_subline(const cs8233_t *dev, uint32_t addr)
{
    /*
     * There are 16 valid bits per line. A valid bit covers four bytes for
     * 32/64 KB cache and eight bytes for 128 KB cache.
     */
    return (dev->regs[CS8233_REG_SRAM_CONFIG] & CS8233_SRAM_SIZE_128K)
               ? (uint8_t) ((addr >> 3) & 0x0fU)
               : (uint8_t) ((addr >> 2) & 0x0fU);
}

/*
 * Observe one cacheable subline read and update the emulated directory.  A hit
 * sets the subline valid bit and updates LRU.  A miss allocates the opposite of
 * the most recently used set unless directory freeze is active.  No data SRAM
 * timing or storage is duplicated here; ordinary 86Box RAM remains the source
 * of data and this observer exists solely for chipset-visible directory state.
 */
static void
cs8233_cache_touch_one(cs8233_t *dev, uint32_t addr)
{
    uint8_t  selected_set;
    uint16_t entry;
    uint16_t tag;
    uint16_t valid_bit;

    if (!(dev->regs[CS8233_REG_CACHE_CTRL] & CS8233_CACHE_ENABLE) ||
        cs8233_address_is_noncacheable(dev, addr))
        return;

    entry     = cs8233_cache_entry(dev, addr);
    tag       = cs8233_cache_tag(dev, addr);
    valid_bit = (uint16_t) (1U << cs8233_cache_subline(dev, addr));

    for (uint8_t set = 0; set < 2; set++) {
        const uint16_t valid = cs8233_directory_get_valid(dev, set, entry);

        if ((valid != 0) &&
            (cs8233_directory_get_tag(dev, set, entry) == tag)) {
            cs8233_directory_set_valid(dev, set, entry,
                                       (uint16_t) (valid | valid_bit));
            dev->directory_lru[entry] = set;
            return;
        }
    }

    /* Frozen directories serve misses from DRAM without allocating a line. */
    if (dev->regs[CS8233_REG_CACHE_CTRL] & CS8233_CACHE_FREEZE)
        return;

    /* Replace the least recently used set: the opposite of the LRU bit. */
    selected_set = (uint8_t) (1U - (dev->directory_lru[entry] & 1U));
    cs8233_directory_set_tag(dev, selected_set, entry, tag);
    cs8233_directory_set_valid(dev, selected_set, entry, valid_bit);
    dev->directory_lru[entry] = selected_set;
}

/*
 * Touch every cache subline intersected by a byte/word/dword read.  Advancing
 * to the next aligned subline avoids double-counting while still handling an
 * access that straddles a boundary.
 */
static void
cs8233_cache_touch_range(cs8233_t *dev, uint32_t addr, uint32_t size)
{
    const uint32_t last = addr + size - 1U;
    const uint8_t shift =
        (dev->regs[CS8233_REG_SRAM_CONFIG] & CS8233_SRAM_SIZE_128K)
            ? 3
            : 2;

    cs8233_cache_touch_one(dev, addr);

    /* The callbacks issue only 1-, 2- or 4-byte accesses: at most two sublines. */
    if ((addr >> shift) != (last >> shift))
        cs8233_cache_touch_one(dev, last);
}

/*
 * Conventional-RAM cache-observer callbacks.  Reads update directory state and
 * then delegate to the normal RAM helpers.  Writes remain write-through and do
 * not allocate lines, matching the limited behaviour required by the POST.
 */
static uint8_t
cs8233_cache_readb(uint32_t addr, void *priv)
{
    cs8233_t *dev = (cs8233_t *) priv;

    cs8233_cache_touch_range(dev, addr, 1);
    return mem_read_ram(addr, NULL);
}

static uint16_t
cs8233_cache_readw(uint32_t addr, void *priv)
{
    cs8233_t *dev = (cs8233_t *) priv;

    cs8233_cache_touch_range(dev, addr, 2);
    return mem_read_ramw(addr, NULL);
}

static uint32_t
cs8233_cache_readl(uint32_t addr, void *priv)
{
    cs8233_t *dev = (cs8233_t *) priv;

    cs8233_cache_touch_range(dev, addr, 4);
    return mem_read_raml(addr, NULL);
}

static void
cs8233_cache_writeb(uint32_t addr, uint8_t val, void *priv)
{
    (void) priv;
    mem_write_ram(addr, val, NULL);
}

static void
cs8233_cache_writew(uint32_t addr, uint16_t val, void *priv)
{
    (void) priv;
    mem_write_ramw(addr, val, NULL);
}

static void
cs8233_cache_writel(uint32_t addr, uint32_t val, void *priv)
{
    (void) priv;
    mem_write_raml(addr, val, NULL);
}

/*
 * Apply HP's observed REG07.bit3 slow/fast selector.  The configured processor
 * remains a 386DX/25; only the effective scheduler/PIT rate is overridden to
 * 8 MHz while the bit is set.  This preserves CPU identity, bus clocks and the
 * memory timing profile while reproducing the BIOS cache benchmark.
 */
static void
cs8233_apply_cpu_clock_mode(cs8233_t *dev)
{
    const uint8_t slow_requested =
        !!(dev->regs[CS8233_REG_BUS_CLOCK] & CS8233_REG07_SLOW_CLOCK);
    const uint32_t requested_speed =
        slow_requested ? CS8233_SLOW_CLOCK_HZ : 0U;
    const uint32_t target_speed =
        slow_requested
            ? CS8233_SLOW_CLOCK_HZ
            : (cpu_s ? cpu_s->rspeed : 0U);

    if ((dev->cpu_clock_slow == slow_requested) &&
        (cpu_get_effective_speed() == target_speed))
        return;

    /*
     * REG07 changes only the effective clock supplied to the configured CPU.
     * It must not select another CPU-table entry or recalculate bus clocks,
     * wait states, CPU identity or the external-cache state controlled by
     * REG20.
     */
    cpu_set_effective_speed(requested_speed);
    dev->cpu_clock_slow = slow_requested;
}

/*
 * Synchronize the generic 86Box external-cache timing flag with REG20.bit7.
 * cpu_update_waitstates() recalculates instruction/data timing without changing
 * the selected CPU model.
 */
static void
cs8233_apply_cpu_cache_timing(uint8_t enable)
{
    const int requested = enable ? 1 : 0;

    if (cpu_cache_ext_enabled == requested)
        return;

    cpu_cache_ext_enabled = requested;
    cpu_update_waitstates();
}

/*
 * Enable or disable the low-memory cache observer and matching CPU timing state
 * after REG20 changes.  The observer is limited below 80000h so it cannot clash
 * with video/ROM mappings or the direct-SRAM diagnostic window.
 */
static void
cs8233_rethink_operational_cache(cs8233_t *dev)
{
    const uint8_t enable =
        !!(dev->regs[CS8233_REG_CACHE_CTRL] & CS8233_CACHE_ENABLE);

    /*
     * REG20.bit7 controls both the directory observer and the CPU-side timing
     * model. This lets firmware measure the same cached/uncached distinction
     * implemented by the physical chipset without changing CPU identity.
     */
    cs8233_apply_cpu_cache_timing(enable);

    if ((dev->cache_low_size == 0) ||
        (enable == dev->cache_low_enabled))
        return;

    if (enable) {
        mem_mapping_enable(&dev->cache_low_mapping);
        mem_set_mem_state(0, dev->cache_low_size,
                          MEM_READ_CACHE | MEM_WRITE_CACHE);
        dev->cache_low_enabled = 1;
    } else {
        mem_mapping_disable(&dev->cache_low_mapping);
        mem_set_mem_state(0, dev->cache_low_size,
                          MEM_READ_INTERNAL | MEM_WRITE_INTERNAL);
        dev->cache_low_enabled = 0;
    }

    flushmmucache_nopc();
}

/*
 * Read an indexed register, synthesizing reserved and read-only status bits
 * while returning ordinary programmable registers from the backing array.
 */
static uint8_t
cs8233_read_register(cs8233_t *dev, uint8_t index)
{
    switch (index) {
        case CS8233_REG_VERSION:
            /* 82C311C version number: bits 7:6 = 10, remaining bits reserved. */
            return CS8233_VERSION_311C;

        case CS8233_REG_BUS_CLOCK:
            /* Bit 4 is latched from the 80387 ERROR signal and is read-only. */
            return (dev->regs[index] & 0x0f) |
                   (cs8233_has_80387() ? CS8233_80387_PRESENT : 0x00);

        case CS8233_REG_IDENT:
            /* Bits 7:3 reserved, bits 2:1 programmable, bit 0 always reads 1. */
            return (dev->regs[index] & 0x06) | CS8233_IDENT_ALWAYS_ONE;

        case CS8233_REG_DIR_DATA:
            return cs8233_directory_read(dev);

        case CS8233_REG_MISC:
            /* Bit 0 reflects the coprocessor-presence state and is status-like. */
            return (dev->regs[index] & 0xc6) |
                   (cs8233_has_80387() ? CS8233_MISC_80387 : 0x00);

        default:
            return dev->regs[index];
    }
}

/*
 * Store an indexed-register write with the documented writable masks.  Side
 * effects are intentionally handled by cs8233_write() after the final masked
 * value is known.
 */
static void
cs8233_write_register(cs8233_t *dev, uint8_t index, uint8_t val)
{
    switch (index) {
        case CS8233_REG_VERSION:
        case CS8233_REG_ERR_ADDR_MSB:
        case CS8233_REG_ERR_ADDR_LSB:
            /* Read-only registers. */
            break;

        case CS8233_REG_BUS_CLOCK:
            /* Bits 7:5 reserved, bit 4 read-only, bits 3:0 writable. */
            dev->regs[index] = val & 0x0f;
            break;

        case CS8233_REG_IDENT:
            /* Only bits 2:1 are meaningful writes; bit 0 always remains set. */
            dev->regs[index] = (val & 0x06) | CS8233_IDENT_ALWAYS_ONE;
            break;

        case CS8233_REG_DIR_CTRL_I:
            /* Bits 2:0 are reserved. */
            dev->regs[index] = val & 0xf8;
            break;

        case CS8233_REG_DIR_ADDR:
            dev->regs[index] = val;
            break;

        case CS8233_REG_DIR_DATA:
            cs8233_directory_write(dev, val);
            break;

        case CS8233_REG_DIR_CTRL_II:
            /* Bits 7:5 are reserved. */
            dev->regs[index] = val & 0x1f;
            break;

        case CS8233_REG_MISC:
            /* Bits 5:3 reserved. Preserve/derive bit 0 instead of accepting it. */
            dev->regs[index] = (val & 0xc6) |
                              (cs8233_has_80387() ? CS8233_MISC_80387 : 0x00);
            break;

        default:
            /* Preserve unimplemented programmable fields for BIOS readback. */
            dev->regs[index] = val;
            break;
    }
}

/*
 * Handle the 22h index / 23h data pair.  Writes to side-effecting registers
 * immediately rebuild the affected clock, cache or memory mappings so the next
 * CPU access observes the new hardware state.
 */
static void
cs8233_write(uint16_t port, uint8_t val, void *priv)
{
    cs8233_t *dev = (cs8233_t *) priv;

    if (port == 0x22) {
        dev->index = val;
        return;
    }

    if (port != 0x23)
        return;

    const uint8_t index = dev->index;

    cs8233_write_register(dev, index, val);

    switch (index) {
        case CS8233_REG_BUS_CLOCK:
            cs8233_apply_cpu_clock_mode(dev);
            break;

        case CS8233_REG_CACHE_CTRL:
            /* REG20.bit2 is active low: zero invalidates every directory row. */
            if (!(dev->regs[CS8233_REG_CACHE_CTRL] & CS8233_CACHE_FLUSH_N))
                cs8233_directory_invalidate(dev);

            cs8233_rethink_direct_sram(dev);
            cs8233_rethink_operational_cache(dev);
            break;

        case CS8233_REG_SRAM_CONFIG:
            cs8233_rethink_direct_sram(dev);
            break;

        case CS8233_REG_MAP_800_9FF:
        case CS8233_REG_MAP_A00_BFF:
            cs8233_rethink_800k_bfff_maps(dev);
            break;

        case CS8233_REG_LOW_BOOT:
        case CS8233_REG_MAP_C00_DFF:
        case CS8233_REG_MAP_E00_FFF:
            cs8233_rethink_shadow_maps(dev, index);
            break;

        default:
            break;
    }
}

/* Return the current index at 22h or the selected register value at 23h. */
static uint8_t
cs8233_read(uint16_t port, void *priv)
{
    cs8233_t *dev = (cs8233_t *) priv;

    if (port == 0x22)
        return dev->index;
    if (port == 0x23)
        return cs8233_read_register(dev, dev->index);

    return 0xff;
}

/* Restore the power-on visibility of conventional and upper memory. */
static void
cs8233_restore_default_memory_maps(void)
{
    mem_set_mem_state(0x80000U, 0x20000U,
                      MEM_READ_INTERNAL | MEM_WRITE_INTERNAL);
    mem_set_mem_state(0xa0000U, 0x20000U,
                      MEM_READ_EXTERNAL | MEM_WRITE_EXTERNAL);
    mem_set_mem_state(0xc0000U, 0x40000U,
                      MEM_READ_EXTANY | MEM_WRITE_EXTANY);
    flushmmucache_nopc();
}

/* Release every mapping and CPU timing override owned by this instance. */
static void
cs8233_disable_runtime_state(cs8233_t *dev)
{
    cpu_set_effective_speed(0);
    dev->cpu_clock_slow = 0;

    mem_mapping_disable(&dev->sram_mapping);
    mem_mapping_disable(&dev->cache_low_mapping);

    if (dev->cache_low_size != 0)
        mem_set_mem_state(0, dev->cache_low_size,
                          MEM_READ_INTERNAL | MEM_WRITE_INTERNAL);

    dev->cache_low_enabled = 0;
    cs8233_apply_cpu_cache_timing(0);
}

/*
 * Restore power-on register values and safe memory decoding.  All temporary
 * mappings and CPU timing overrides are removed before state is cleared, then
 * the reset ROM and option-ROM regions are made externally visible for POST.
 */
static void
cs8233_reset(void *priv)
{
    cs8233_t *dev = (cs8233_t *) priv;

    cs8233_disable_runtime_state(dev);

    /* Clear all programmable, SRAM and cache-directory state. */
    memset(dev->regs, 0, sizeof(dev->regs));
    memset(dev->cache_sram, 0, sizeof(dev->cache_sram));
    memset(dev->directory_tag, 0, sizeof(dev->directory_tag));
    memset(dev->directory_valid, 0, sizeof(dev->directory_valid));
    memset(dev->directory_lru, 0, sizeof(dev->directory_lru));
    dev->index             = 0;
    dev->sram_window_base  = 0;
    dev->sram_size         = 0;
    dev->upper_map_written = 0;

    /*
     * Restore safe power-on decoding. The RAM backing remains physically
     * present behind A0000h-FFFFFh, but video/option/system ROM space must be
     * externally visible until REG0D-REG0F are programmed by POST.
     */
    cs8233_restore_default_memory_maps();

    /* Documented reset/read values that matter during early POST. */
    dev->regs[CS8233_REG_VERSION]     = CS8233_VERSION_311C;
    dev->regs[CS8233_REG_IDENT]       = CS8233_IDENT_ALWAYS_ONE;
    dev->regs[CS8233_REG_CACHE_CTRL]  = 0x0d; /* Documented reset value. */
    dev->regs[CS8233_REG_DIR_CTRL_I]  = 0x40; /* Documented reset value. */
    dev->regs[CS8233_REG_DIR_ADDR]    = 0xff; /* Documented reset value. */
    dev->regs[CS8233_REG_DIR_CTRL_II] = 0x00;
    dev->regs[CS8233_REG_MISC] =
        cs8233_has_80387() ? CS8233_MISC_80387 : 0x00;
}

/*
 * Allocate the chipset, create initially-disabled SRAM/cache mappings, connect
 * the standard upper-memory RAM backing used for shadowing, reset the device and
 * finally register the indexed I/O ports.
 */
static void *
cs8233_init(const device_t *info)
{
    cs8233_t *dev = (cs8233_t *) calloc(1, sizeof(cs8233_t));

    (void) info;

    if (dev == NULL)
        return NULL;

    /* Start with an empty mapping. REG20/REG24 will position and enable it. */
    mem_mapping_add(&dev->sram_mapping,
                    0, 0,
                    cs8233_sram_readb,
                    cs8233_sram_readw,
                    cs8233_sram_readl,
                    cs8233_sram_writeb,
                    cs8233_sram_writew,
                    cs8233_sram_writel,
                    NULL,
                    MEM_MAPPING_INTERNAL,
                    dev);

    /*
     * Route only conventional low RAM through the CACHE access class while
     * REG20.bit7 is set. Keeping the observer below 80000h avoids conflicts
     * with the CS8233 direct-SRAM window and upper-memory maps.
     */
    dev->cache_low_size = (uint32_t) mem_size << 10;
    if (dev->cache_low_size > CS8233_CACHE_LOW_LIMIT)
        dev->cache_low_size = CS8233_CACHE_LOW_LIMIT;

    mem_mapping_add(&dev->cache_low_mapping,
                    0, dev->cache_low_size,
                    cs8233_cache_readb,
                    cs8233_cache_readw,
                    cs8233_cache_readl,
                    cs8233_cache_writeb,
                    cs8233_cache_writew,
                    cs8233_cache_writel,
                    NULL,
                    MEM_MAPPING_CACHE,
                    dev);
    mem_mapping_disable(&dev->cache_low_mapping);

    /*
     * Use 86Box's standard upper-memory RAM mapping as the shadow backing.
     * This is the same model used by the CS8230: A0000h-FFFFFh is backed by
     * the global RAM array, while REG0D-REG0F and REG09 select which blocks
     * are visible and whether writes are permitted. Keeping data accesses and
     * instruction fetches on ram_mid_mapping avoids a second competing RAM
     * implementation for option-ROM and system-BIOS shadowing.
     */
    if (mem_size > 768) {
        const uint32_t mid_size = (mem_size > 1024)
                                      ? 0x60000U
                                      : 0x20000U +
                                            ((uint32_t) (mem_size - 768) << 10);

        mem_mapping_set_addr(&ram_mid_mapping, 0xa0000U, mid_size);
        mem_mapping_set_exec(&ram_mid_mapping, ram + 0xa0000U);
    }

    cs8233_reset(dev);

    /*
     * Register only the CS8233 indexed configuration ports. Board-specific
     * latches and the real 8042/port 92h devices belong to the machine layer.
     */
    io_sethandler(0x0022, 0x0002,
                  cs8233_read, NULL, NULL,
                  cs8233_write, NULL, NULL,
                  dev);

    return dev;
}

/*
 * Undo every global mapping/timing change made by the chipset before releasing
 * its state.  This is required when switching machines without restarting
 * 86Box, otherwise the following machine could inherit HP cache or shadow state.
 */
static void
cs8233_close(void *priv)
{
    cs8233_t *dev = (cs8233_t *) priv;

    cs8233_disable_runtime_state(dev);
    cs8233_restore_default_memory_maps();
    free(dev);
}

/* Public chipset descriptor used by machine_at_hpvectra386_init(). */
const device_t cs8233_device = {
    .name          = "C&T CS8233 (PEAK)",
    .internal_name = "cs8233",
    .flags         = 0,
    .local         = 0,
    .init          = cs8233_init,
    .close         = cs8233_close,
    .reset         = cs8233_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = NULL
};
