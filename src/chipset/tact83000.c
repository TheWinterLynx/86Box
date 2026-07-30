/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          Texas Instruments TACT83000 chipset.
 *
 * Architecture and implementation policy:
 *   - All chipset-specific behaviour remains inside this device.
 *   - The 86Box CPU and generic memory core are used through public helpers;
 *     no machine-specific execution or address-masking hooks are required.
 *   - Callback mappings remain installed permanently and mem_set_mem_state()
 *     selects whether a page reaches translated DRAM or the external bus.
 *
 * Implemented for the HP Vectra 386/20N:
 *   - 16-bit configuration index/data ports at 0026h/0024h.
 *   - MCU page-mapping RAM (PMRAM), covering 32 MiB in 64 KiB pages.
 *   - Four DRAM banks with the aliasing used by the BIOS size probe.
 *   - A0000h-BFFFFh MCU aperture control and C0000h-FFFFFh shadow control.
 *   - Relocation of the RAM hidden by the upper-memory hole.
 *   - ATU A20 gate control through register 0803h bit 10.
 *   - HP's bank-swapped 128 KiB BIOS alias at FE0000h-FFFFFFh.
 *
 * PMRAM uses permanent callback mappings. Per-page memory state selects the
 * callback or the external bus, preventing disabled entries from leaking
 * through 86Box's linear RAM mappings and avoiding stale direct-exec pointers.
 *
 * Not yet modeled: undocumented register semantics outside these paths, ATU
 * fast reset, detailed bus timing, parity/NMI and cache-control side effects.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <86box/86box.h>
#include <86box/device.h>
#include <86box/io.h>
#include <86box/mem.h>
#include <86box/plat_unused.h>
#include <86box/rom.h>

#define TACT83000_DATA_PORT              0x0024
#define TACT83000_INDEX_PORT             0x0026
#define TACT83000_IO_SIZE                4
#define TACT83000_REG_COUNT              0x10000U

#define TACT83000_PMRAM_FIRST            0x8000U
#define TACT83000_PMRAM_LAST             0x87fcU
#define TACT83000_PMRAM_STEP             4U

#define TACT83000_PAGE_SHIFT             16U
#define TACT83000_PAGE_SIZE              (1U << TACT83000_PAGE_SHIFT)
#define TACT83000_PAGE_MASK              (TACT83000_PAGE_SIZE - 1U)
#define TACT83000_PAGE_COUNT             512U
#define TACT83000_BANK_COUNT             4U

#define TACT83000_CONVENTIONAL_BASE      0x00000000U
#define TACT83000_CONVENTIONAL_SIZE      0x000a0000U
#define TACT83000_HOLE_BASE              0x000a0000U
#define TACT83000_HOLE_SIZE              0x00060000U
#define TACT83000_HIGH_BASE              0x00100000U
#define TACT83000_HIGH_SIZE              0x01f00000U

#define TACT83000_SHADOW_BLOCK_SIZE      0x00004000U
#define TACT83000_REG_MCU_CONTROL        0x0002U
#define TACT83000_REG_SHADOW_CD          0x0006U
#define TACT83000_REG_SHADOW_EF          0x0007U
#define TACT83000_REG_ATU_MISC           0x0803U
#define TACT83000_ATU_A20_GATE           0x0400U
#define TACT83000_MCU_ENABLE             0x8000U
#define TACT83000_AB_EXTERNAL            0x0100U

#define TACT83000_HIGH_BIOS_BASE         0x00fe0000U
#define TACT83000_HIGH_BIOS_SIZE         0x00020000U
#define TACT83000_HIGH_BIOS_MASK         (TACT83000_HIGH_BIOS_SIZE - 1U)
#define TACT83000_HIGH_BIOS_BANK_SIZE    0x00010000U
#define TACT83000_HIGH_BIOS_FIRST_PAGE   \
    (TACT83000_HIGH_BIOS_BASE >> TACT83000_PAGE_SHIFT)
#define TACT83000_HIGH_BIOS_LAST_PAGE    \
    ((TACT83000_HIGH_BIOS_BASE + TACT83000_HIGH_BIOS_SIZE - 1U) >> \
     TACT83000_PAGE_SHIFT)

#define TACT83000_MEM_INTERNAL           \
    (MEM_READ_INTERNAL | MEM_WRITE_INTERNAL)
#define TACT83000_MEM_EXTERNAL           \
    (MEM_READ_EXTANY | MEM_WRITE_EXTANY)

typedef struct tact83000_t {
    uint16_t index;
    uint16_t regs[TACT83000_REG_COUNT];

    uint32_t bank_base[TACT83000_BANK_COUNT];
    uint32_t bank_size[TACT83000_BANK_COUNT];

    mem_mapping_t conventional_mapping;
    mem_mapping_t hole_mapping;
    mem_mapping_t high_mapping;

    uint32_t bios_high_original_base;
    uint32_t bios_high_original_size;

    bool top_remap_enabled;
    bool high_bios_alias_installed;
} tact83000_t;

/*
 * Direct execution requires a contiguous image of the swapped high ROM:
 *
 *   FE0000h-FEFFFFh -> ROM[10000h-1FFFFh] (system BIOS)
 *   FF0000h-FFFFFFh -> ROM[00000h-0FFFFh] (utility/SETUP and reset alias)
 */
static uint8_t tact83000_high_bios_image[TACT83000_HIGH_BIOS_SIZE];

/*
 * Convert a logical 64 KiB page number into its PMRAM register index.
 *
 * TACT83000 PMRAM entries are not stored consecutively: every entry occupies
 * one 16-bit register at four-index intervals.  Centralizing the conversion is
 * important because the same rule is used by translation, register writes,
 * reset seeding and top-remap detection; duplicating the arithmetic would make
 * those paths easy to desynchronize.
 */
static uint16_t
tact83000_pmram_index(uint32_t logical_page)
{
    return (uint16_t) (TACT83000_PMRAM_FIRST +
                       (logical_page * TACT83000_PMRAM_STEP));
}

/*
 * Return whether a configuration index addresses a valid PMRAM entry.
 *
 * The configuration space contains both ordinary registers and the page map.
 * This test lets the write handler update only the affected memory page when a
 * PMRAM register changes, avoiding an unnecessary 32 MiB-wide recalculation.
 */
static bool
tact83000_is_pmram_index(uint16_t index)
{
    return (index >= TACT83000_PMRAM_FIRST) &&
           (index <= TACT83000_PMRAM_LAST) &&
           ((index & (TACT83000_PMRAM_STEP - 1U)) == 0);
}

/*
 * Identify logical pages A0000h-FFFFFh, the PC upper-memory hole.
 *
 * These six pages cannot use the generic PMRAM policy: A0000h-BFFFFh are an
 * MCU-controlled aperture and C0000h-FFFFFh are divided into 16 KiB shadow
 * blocks.  Keeping the range test explicit prevents ordinary RAM state from
 * overriding video, option-ROM or system-BIOS mappings.
 */
static bool
tact83000_page_is_upper_hole(uint32_t logical_page)
{
    return (logical_page >= 0x0aU) && (logical_page <= 0x0fU);
}

/*
 * Read one byte from the bank-swapped high BIOS alias.
 *
 * Data reads must observe exactly the same image as direct instruction fetches.
 * The callback is therefore backed by the contiguous swapped image built by
 * tact83000_install_high_bios_alias(), rather than by ad-hoc ROM offsets.
 */
static uint8_t
tact83000_high_bios_read(uint32_t addr, UNUSED(void *priv))
{
    return tact83000_high_bios_image[addr & TACT83000_HIGH_BIOS_MASK];
}

/*
 * Read a little-endian 16-bit word from the high BIOS alias.
 *
 * A dedicated word callback preserves wraparound inside the 128 KiB decoded
 * window and avoids relying on host alignment or on two unrelated mappings at
 * the 64 KiB bank boundary.
 */
static uint16_t
tact83000_high_bios_readw(uint32_t addr, UNUSED(void *priv))
{
    uint16_t value;

    value  = tact83000_high_bios_image[
        addr & TACT83000_HIGH_BIOS_MASK];
    value |= (uint16_t) tact83000_high_bios_image[
        (addr + 1U) & TACT83000_HIGH_BIOS_MASK] << 8;

    return value;
}

/*
 * Read a little-endian 32-bit value from the high BIOS alias.
 *
 * Long reads may cross the boundary between the system-BIOS and utility banks.
 * Building the value byte by byte with the alias mask reproduces the chipset's
 * continuous 128 KiB decode for both aligned and unaligned accesses.
 */
static uint32_t
tact83000_high_bios_readl(uint32_t addr, UNUSED(void *priv))
{
    uint32_t value;

    value  = tact83000_high_bios_image[
        addr & TACT83000_HIGH_BIOS_MASK];
    value |= (uint32_t) tact83000_high_bios_image[
        (addr + 1U) & TACT83000_HIGH_BIOS_MASK] << 8;
    value |= (uint32_t) tact83000_high_bios_image[
        (addr + 2U) & TACT83000_HIGH_BIOS_MASK] << 16;
    value |= (uint32_t) tact83000_high_bios_image[
        (addr + 3U) & TACT83000_HIGH_BIOS_MASK] << 24;

    return value;
}

/*
 * Install the HP-specific 128 KiB BIOS alias at FE0000h-FFFFFFh.
 *
 * The D2480 ROM is stored in normal low-memory order, but the TACT83000 high
 * window exposes its two 64 KiB banks in the opposite order.  The BIOS copies
 * SETUP code from FF8000h and also expects the reset path at FFFFF0h, so a
 * generic mirrored BIOS mapping is insufficient.  A single contiguous image
 * is used for callback reads and direct execution to prevent fetch/data
 * mismatches in the CPU core.
 */
static void
tact83000_install_high_bios_alias(tact83000_t *dev)
{
    memcpy(tact83000_high_bios_image,
           rom + TACT83000_HIGH_BIOS_BANK_SIZE,
           TACT83000_HIGH_BIOS_BANK_SIZE);
    memcpy(tact83000_high_bios_image + TACT83000_HIGH_BIOS_BANK_SIZE,
           rom,
           TACT83000_HIGH_BIOS_BANK_SIZE);

    mem_mapping_set_addr(&bios_high_mapping,
                         TACT83000_HIGH_BIOS_BASE,
                         TACT83000_HIGH_BIOS_SIZE);
    mem_mapping_set_handler(&bios_high_mapping,
                            tact83000_high_bios_read,
                            tact83000_high_bios_readw,
                            tact83000_high_bios_readl,
                            NULL, NULL, NULL);
    mem_mapping_set_exec(&bios_high_mapping, tact83000_high_bios_image);

    dev->high_bios_alias_installed = true;
    flushmmucache();
}

/*
 * Derive the four physical DRAM banks represented by the emulated MCU.
 *
 * The HP 386/20N accepts 512 KiB, 2 MiB and 8 MiB 16-bit banks.  The BIOS does
 * not read a size register; it detects absent address lines by alias probing.
 * Describing RAM as real banks, rather than as one flat array, is therefore
 * required for the POST memory test to distinguish the supported board
 * populations correctly.
 */
static void
tact83000_configure_banks(tact83000_t *dev)
{
    static const uint32_t supported_sizes[] = {
        8U * 1024U * 1024U,
        2U * 1024U * 1024U,
        512U * 1024U
    };

    uint32_t remaining = (uint32_t) mem_size << 10;
    uint32_t base      = 0;

    memset(dev->bank_base, 0, sizeof(dev->bank_base));
    memset(dev->bank_size, 0, sizeof(dev->bank_size));

    for (uint32_t bank = 0;
         (bank < TACT83000_BANK_COUNT) && (remaining != 0);
         bank++) {
        uint32_t selected = 0;

        for (uint32_t i = 0;
             i < (sizeof(supported_sizes) / sizeof(supported_sizes[0]));
             i++) {
            if (remaining >= supported_sizes[i]) {
                selected = supported_sizes[i];
                break;
            }
        }

        if (selected == 0)
            break;

        dev->bank_base[bank] = base;
        dev->bank_size[bank] = selected;
        base                 += selected;
        remaining            -= selected;
    }
}

/*
 * Decode one PMRAM entry and return the physical base of its 64 KiB page.
 *
 * Besides checking the enable bit and selected bank, this function deliberately
 * wraps page address bits that are not implemented by a smaller DRAM bank.
 * That aliasing is observable hardware behaviour and is the mechanism used by
 * the HP BIOS to identify 512 KiB, 2 MiB and 8 MiB banks.
 */
static bool
tact83000_decode_entry(const tact83000_t *dev,
                       uint16_t entry,
                       uint32_t *physical_base)
{
    uint32_t bank;
    uint32_t bank_pages;
    uint32_t page_in_bank;
    uint32_t physical;

    if (!(entry & 0x8000U))
        return false;

    bank = (entry >> 13) & 0x03U;
    if (dev->bank_size[bank] == 0)
        return false;

    bank_pages = dev->bank_size[bank] >> TACT83000_PAGE_SHIFT;
    page_in_bank = ((entry & 0x1ffcU) >> 2) & (bank_pages - 1U);
    physical = dev->bank_base[bank] +
               (page_in_bank << TACT83000_PAGE_SHIFT);

    if (physical >= ((uint32_t) mem_size << 10))
        return false;

    *physical_base = physical;
    return true;
}

/*
 * Test whether a logical page currently resolves to installed DRAM.
 *
 * Memory-state recalculation often needs only a yes/no answer, not the final
 * byte address.  Keeping that query separate makes the shadow and aperture
 * paths explicit while still sharing all PMRAM validity and bank-wrap rules.
 */
static bool
tact83000_entry_enabled(const tact83000_t *dev, uint32_t logical_page)
{
    uint32_t physical_base;

    return (logical_page < TACT83000_PAGE_COUNT) &&
           tact83000_decode_entry(
               dev,
               dev->regs[tact83000_pmram_index(logical_page)],
               &physical_base);
}

/*
 * Translate a logical CPU address through PMRAM into backing 86Box RAM.
 *
 * Permanent callback mappings cover the full TACT83000 address space.  Every
 * actual RAM access must therefore pass through this routine so disabled pages
 * return an open-bus value instead of leaking through 86Box's flat RAM map.
 */
static bool
tact83000_translate(const tact83000_t *dev,
                    uint32_t logical_addr,
                    uint32_t *physical_addr)
{
    const uint32_t logical_page = logical_addr >> TACT83000_PAGE_SHIFT;
    uint32_t physical_base;

    if ((logical_page >= TACT83000_PAGE_COUNT) ||
        !tact83000_decode_entry(
            dev,
            dev->regs[tact83000_pmram_index(logical_page)],
            &physical_base)) {
        return false;
    }

    *physical_addr = physical_base + (logical_addr & TACT83000_PAGE_MASK);
    return true;
}

/*
 * Service an 8-bit read through the PMRAM translation layer.
 *
 * Disabled or unpopulated entries read as FFh, matching an undriven memory bus.
 * Enabled entries are forwarded to the emulator's canonical RAM helpers so
 * dirty tracking and the rest of the memory subsystem remain intact.
 */
static uint8_t
tact83000_read_ram(uint32_t addr, void *priv)
{
    tact83000_t *dev = (tact83000_t *) priv;
    uint32_t physical;

    if (!tact83000_translate(dev, addr, &physical))
        return 0xff;

    return mem_read_ram(physical, NULL);
}

/*
 * Service a 16-bit read through PMRAM.
 *
 * A word wholly contained in one logical page uses the fast RAM helper.  A read
 * at offset FFFFh is split into byte accesses because the next byte may map to
 * a different bank or to an external/disabled page.
 */
static uint16_t
tact83000_read_ramw(uint32_t addr, void *priv)
{
    tact83000_t *dev = (tact83000_t *) priv;
    uint32_t physical;
    uint16_t value;

    if (((addr & TACT83000_PAGE_MASK) <= 0xfffeU) &&
        tact83000_translate(dev, addr, &physical)) {
        return mem_read_ramw(physical, NULL);
    }

    value  = tact83000_read_ram(addr, priv);
    value |= (uint16_t) tact83000_read_ram(addr + 1U, priv) << 8;
    return value;
}

/*
 * Service a 32-bit read through PMRAM.
 *
 * Long accesses contained in one page take the direct fast path.  Boundary
 * crossings are reconstructed from four byte reads so each byte receives the
 * independently programmed PMRAM translation required by the real chipset.
 */
static uint32_t
tact83000_read_raml(uint32_t addr, void *priv)
{
    tact83000_t *dev = (tact83000_t *) priv;
    uint32_t physical;
    uint32_t value;

    if (((addr & TACT83000_PAGE_MASK) <= 0xfffcU) &&
        tact83000_translate(dev, addr, &physical)) {
        return mem_read_raml(physical, NULL);
    }

    value  = tact83000_read_ram(addr, priv);
    value |= (uint32_t) tact83000_read_ram(addr + 1U, priv) << 8;
    value |= (uint32_t) tact83000_read_ram(addr + 2U, priv) << 16;
    value |= (uint32_t) tact83000_read_ram(addr + 3U, priv) << 24;
    return value;
}

/*
 * Service an 8-bit write through the PMRAM translation layer.
 *
 * Writes to disabled pages are discarded, while enabled pages are passed to
 * the standard RAM helper.  This prevents a hidden flat mapping from modifying
 * memory that the MCU has disconnected from the CPU address space.
 */
static void
tact83000_write_ram(uint32_t addr, uint8_t value, void *priv)
{
    tact83000_t *dev = (tact83000_t *) priv;
    uint32_t physical;

    if (tact83000_translate(dev, addr, &physical))
        mem_write_ram(physical, value, NULL);
}

/*
 * Service a 16-bit write through PMRAM.
 *
 * The optimized path is safe only when both bytes remain in the same logical
 * page.  Cross-page writes are split so a boundary can legitimately target two
 * different physical banks or one enabled and one disabled page.
 */
static void
tact83000_write_ramw(uint32_t addr, uint16_t value, void *priv)
{
    tact83000_t *dev = (tact83000_t *) priv;
    uint32_t physical;

    if (((addr & TACT83000_PAGE_MASK) <= 0xfffeU) &&
        tact83000_translate(dev, addr, &physical)) {
        mem_write_ramw(physical, value, NULL);
        return;
    }

    tact83000_write_ram(addr, value & 0xffU, priv);
    tact83000_write_ram(addr + 1U, value >> 8, priv);
}

/*
 * Service a 32-bit write through PMRAM.
 *
 * As with reads, a page-local operation uses the native RAM helper and a
 * boundary-crossing operation is decomposed byte by byte.  This preserves exact
 * mapping semantics without penalizing the overwhelmingly common aligned case.
 */
static void
tact83000_write_raml(uint32_t addr, uint32_t value, void *priv)
{
    tact83000_t *dev = (tact83000_t *) priv;
    uint32_t physical;

    if (((addr & TACT83000_PAGE_MASK) <= 0xfffcU) &&
        tact83000_translate(dev, addr, &physical)) {
        mem_write_raml(physical, value, NULL);
        return;
    }

    tact83000_write_ram(addr, value & 0xffU, priv);
    tact83000_write_ram(addr + 1U, (value >> 8) & 0xffU, priv);
    tact83000_write_ram(addr + 2U, (value >> 16) & 0xffU, priv);
    tact83000_write_ram(addr + 3U, (value >> 24) & 0xffU, priv);
}

/*
 * Translate a two-bit TACT83000 shadow mode into 86Box memory-state flags.
 *
 * The chipset controls read and write routing independently for every 16 KiB
 * block.  Expressing the conversion in one helper keeps ROM-read/RAM-write and
 * the other split modes consistent across C0000h-FFFFFh.
 */
static uint16_t
tact83000_shadow_state(uint8_t mode)
{
    return ((mode & 0x02U) ? MEM_READ_INTERNAL : MEM_READ_EXTANY) |
           ((mode & 0x01U) ? MEM_WRITE_INTERNAL : MEM_WRITE_EXTANY);
}

/*
 * Recalculate one 64 KiB page in the A0000h-FFFFFh upper-memory region.
 *
 * A0000h-BFFFFh use the MCU aperture enable/external bits, whereas the C-F
 * pages contain four independently controlled 16 KiB shadow blocks.  This
 * specialized path is necessary so video memory, option ROMs and the system
 * BIOS continue to reach the external bus unless the BIOS explicitly enables
 * internal RAM for the corresponding region.
 */
static void
tact83000_recalc_upper_page(tact83000_t *dev, uint32_t logical_page)
{
    const uint32_t logical_base = logical_page << TACT83000_PAGE_SHIFT;
    const bool entry_enabled = tact83000_entry_enabled(dev, logical_page);
    uint16_t control;
    uint8_t control_byte;

    if (!tact83000_page_is_upper_hole(logical_page))
        return;

    if (logical_page <= 0x0bU) {
        const bool internal =
            entry_enabled &&
            (dev->regs[TACT83000_REG_MCU_CONTROL] & TACT83000_MCU_ENABLE) &&
            !(dev->regs[TACT83000_REG_MCU_CONTROL] & TACT83000_AB_EXTERNAL);

        mem_set_mem_state(logical_base,
                          TACT83000_PAGE_SIZE,
                          internal ? TACT83000_MEM_INTERNAL :
                                     TACT83000_MEM_EXTERNAL);
        return;
    }

    control = (logical_page <= 0x0dU) ?
                  dev->regs[TACT83000_REG_SHADOW_CD] :
                  dev->regs[TACT83000_REG_SHADOW_EF];
    control_byte = (logical_page & 1U) ?
                       (uint8_t) (control >> 8) : (uint8_t) control;

    for (uint32_t block = 0; block < 4U; block++) {
        const uint8_t mode =
            (control_byte >> (block * 2U)) & 0x03U;
        const uint16_t state = entry_enabled ?
                                   tact83000_shadow_state(mode) :
                                   TACT83000_MEM_EXTERNAL;

        mem_set_mem_state(logical_base +
                              (block * TACT83000_SHADOW_BLOCK_SIZE),
                          TACT83000_SHADOW_BLOCK_SIZE,
                          state);
    }
}

/*
 * Reapply all upper-memory aperture and shadow states.
 *
 * Registers 0002h, 0006h and 0007h affect several pages or sub-page blocks at
 * once.  Recalculating only this six-page region is both clearer and cheaper
 * than rebuilding the complete 512-entry PMRAM map after each control write.
 */
static void
tact83000_recalc_upper(tact83000_t *dev)
{
    for (uint32_t page = 0x0aU; page <= 0x0fU; page++)
        tact83000_recalc_upper_page(dev, page);
}

/*
 * Detect the exact PMRAM pattern used by the BIOS for the 256 KiB top remap.
 *
 * The HP firmware relocates RAM hidden by A0000h-BFFFFh and D0000h-EFFFFh to
 * four pages immediately above installed memory.  86Box has a matching remap
 * primitive, but enabling it merely because high pages are present would be
 * wrong; this function verifies every source and destination entry first.
 */
static bool
tact83000_top_remap_pattern(const tact83000_t *dev)
{
    static const uint32_t physical_pages[4] = {
        0x000a0000U, 0x000b0000U, 0x000d0000U, 0x000e0000U
    };
    static const uint32_t source_pages[4] = {
        0x0aU, 0x0bU, 0x0dU, 0x0eU
    };

    const uint32_t top_page = (uint32_t) mem_size >> 6;

    if ((mem_size < 1024) ||
        ((top_page + 3U) >= TACT83000_PAGE_COUNT)) {
        return false;
    }

    for (uint32_t i = 0; i < 4U; i++) {
        uint32_t physical_base;
        const uint16_t source_entry =
            dev->regs[tact83000_pmram_index(source_pages[i])];
        const uint16_t top_entry =
            dev->regs[tact83000_pmram_index(top_page + i)];

        if ((source_entry != 0) ||
            !tact83000_decode_entry(dev, top_entry, &physical_base) ||
            (physical_base != physical_pages[i])) {
            return false;
        }
    }

    return true;
}

/*
 * Enable or disable 86Box's top-memory remap when the PMRAM pattern changes.
 *
 * The BIOS builds the pattern incrementally, so this helper is called after
 * every relevant PMRAM write.  Tracking the current state avoids repeatedly
 * rebuilding global memory mappings when the requested state is unchanged.
 */
static void
tact83000_update_top_remap(tact83000_t *dev)
{
    const bool wanted = tact83000_top_remap_pattern(dev);

    if (wanted == dev->top_remap_enabled)
        return;

    mem_remap_top_ex_nomid(wanted ? -256 : 0, (uint32_t) mem_size);
    dev->top_remap_enabled = wanted;
}

/*
 * Recalculate 86Box memory routing for one logical 64 KiB page.
 *
 * The high BIOS alias has priority over PMRAM, the upper-memory hole delegates
 * to its shadow/aperture rules, and all other pages follow their PMRAM enable
 * state.  This ordering is essential: otherwise BIOS writes to pages FEh/FFh
 * can accidentally hide the ROM window from which SETUP and reset code run.
 */
static void
tact83000_recalc_page(tact83000_t *dev, uint32_t logical_page)
{
    uint32_t logical_base;
    bool enabled;

    if (logical_page >= TACT83000_PAGE_COUNT)
        return;

    /* The HP high-ROM alias always wins over PMRAM pages FEh and FFh. */
    if (dev->high_bios_alias_installed &&
        (logical_page >= TACT83000_HIGH_BIOS_FIRST_PAGE) &&
        (logical_page <= TACT83000_HIGH_BIOS_LAST_PAGE)) {
        mem_set_mem_state(logical_page << TACT83000_PAGE_SHIFT,
                          TACT83000_PAGE_SIZE,
                          TACT83000_MEM_EXTERNAL);
        return;
    }

    if (tact83000_page_is_upper_hole(logical_page)) {
        tact83000_recalc_upper_page(dev, logical_page);
        return;
    }

    logical_base = logical_page << TACT83000_PAGE_SHIFT;
    enabled      = tact83000_entry_enabled(dev, logical_page);

    mem_set_mem_state(logical_base,
                      TACT83000_PAGE_SIZE,
                      enabled ? TACT83000_MEM_INTERNAL :
                                TACT83000_MEM_EXTERNAL);
}

/*
 * Rebuild memory-state routing for the complete 32 MiB TACT83000 map.
 *
 * A full pass is required after reset and initial power-on seeding because no
 * previous 86Box mapping state can be trusted.  Runtime PMRAM writes use the
 * single-page path instead; this full routine intentionally remains uncommon.
 */
static void
tact83000_recalc_all_pages(tact83000_t *dev)
{
    for (uint32_t page = 0; page < TACT83000_PAGE_COUNT; page++)
        tact83000_recalc_page(dev, page);

    tact83000_update_top_remap(dev);
    flushmmucache();
}

/*
 * Create the linear PMRAM layout visible before the BIOS reprograms the MCU.
 *
 * POST must be able to execute and access conventional memory before it has
 * discovered the installed banks.  Seeding one linear entry per physical page
 * supplies that usable power-on state while retaining the real bank identity
 * needed by the subsequent alias-based size probe.
 */
static void
tact83000_seed_power_on_map(tact83000_t *dev)
{
    uint32_t logical_page = 0;

    for (uint32_t bank = 0; bank < TACT83000_BANK_COUNT; bank++) {
        const uint32_t pages =
            dev->bank_size[bank] >> TACT83000_PAGE_SHIFT;

        for (uint32_t page = 0; page < pages; page++) {
            uint16_t index;
            uint16_t entry;

            if (logical_page >= TACT83000_PAGE_COUNT)
                return;

            index = tact83000_pmram_index(logical_page);
            entry = (uint16_t) (0x8000U |
                                (bank << 13) |
                                ((logical_page << 2) & 0x1ffcU));

            dev->regs[index] = entry;
            logical_page++;
        }
    }
}

/*
 * Feed ATU register 0803h bit 10 into 86Box's combined A20 gate.
 *
 * The keyboard controller and the chipset are independent A20 sources on the
 * real board.  Updating mem_a20_chipset, rather than forcing the final line
 * directly, lets the existing 86Box combiner preserve correct interaction with
 * the 8042 source.
 */
static void
tact83000_recalc_a20(const tact83000_t *dev)
{
    const int new_state =
        !!(dev->regs[TACT83000_REG_ATU_MISC] & TACT83000_ATU_A20_GATE);

    if (mem_a20_chipset != new_state) {
        mem_a20_chipset = new_state;
        mem_a20_recalc();
    }
}

/*
 * Handle 16-bit reads from the TACT83000 index/data register pair.
 *
 * The hardware exposes its entire configuration and PMRAM space through one
 * selected index at 0026h and one data port at 0024h.  Only word accesses are
 * modeled because that is the documented interface and the access form used by
 * the HP BIOS.
 */
static uint16_t
tact83000_readw(uint16_t port, void *priv)
{
    tact83000_t *dev = (tact83000_t *) priv;

    if (port == TACT83000_DATA_PORT)
        return dev->regs[dev->index];
    if (port == TACT83000_INDEX_PORT)
        return dev->index;

    return 0xffff;
}

/*
 * Handle 16-bit writes to the TACT83000 index/data register pair.
 *
 * Besides storing the register value, this is the central side-effect
 * dispatcher: PMRAM writes update one page and possible top remap, ATU 0803h
 * updates A20, and MCU/shadow controls rebuild the upper-memory routing.  Values
 * that do not change are ignored to avoid needless MMU flushes.
 */
static void
tact83000_writew(uint16_t port, uint16_t value, void *priv)
{
    tact83000_t *dev = (tact83000_t *) priv;

    if (port == TACT83000_INDEX_PORT) {
        dev->index = value;
        return;
    }

    if (port == TACT83000_DATA_PORT) {
        const uint16_t index = dev->index;
        const uint16_t old   = dev->regs[index];

        dev->regs[index] = value;
        if (old == value)
            return;

        if (tact83000_is_pmram_index(index)) {
            const uint32_t logical_page =
                (index - TACT83000_PMRAM_FIRST) / TACT83000_PMRAM_STEP;

            tact83000_recalc_page(dev, logical_page);
            tact83000_update_top_remap(dev);
            flushmmucache();
        } else if (index == TACT83000_REG_ATU_MISC) {
            tact83000_recalc_a20(dev);
        } else if ((index == TACT83000_REG_MCU_CONTROL) ||
                   (index == TACT83000_REG_SHADOW_CD) ||
                   (index == TACT83000_REG_SHADOW_EF)) {
            tact83000_recalc_upper(dev);
            flushmmucache();
        }
    }
}

/*
 * Restore the chipset to the emulated power-on state.
 *
 * Reset reinstalls the HP high-ROM alias, removes any previous top remap and
 * chipset A20 request, clears configuration registers, disables the generic
 * mid-RAM mapping that would bypass PMRAM, reconstructs physical banks and
 * seeds a usable linear map for POST.
 */
static void
tact83000_reset(void *priv)
{
    tact83000_t *dev = (tact83000_t *) priv;

    tact83000_install_high_bios_alias(dev);

    if (dev->top_remap_enabled) {
        mem_remap_top_ex_nomid(0, (uint32_t) mem_size);
        dev->top_remap_enabled = false;
    }

    if (mem_a20_chipset) {
        mem_a20_chipset = 0;
        mem_a20_recalc();
    }

    dev->index = 0;
    memset(dev->regs, 0, sizeof(dev->regs));

    /* Prevent the generic direct mapping from bypassing dynamic PMRAM state. */
    mem_mapping_disable(&ram_mid_mapping);

    tact83000_configure_banks(dev);
    tact83000_seed_power_on_map(dev);
    tact83000_recalc_all_pages(dev);
}

/*
 * Remove the chipset and restore every global 86Box resource it changed.
 *
 * The device temporarily owns configuration ports, the global high-BIOS
 * mapping, top-memory remap and one A20 source.  Restoring all four is required
 * when changing machines or closing an emulation session; leaving any of them
 * active would contaminate the next machine instance.
 */
static void
tact83000_close(void *priv)
{
    tact83000_t *dev = (tact83000_t *) priv;

    if (dev == NULL)
        return;

    io_removehandler(TACT83000_DATA_PORT,
                     TACT83000_IO_SIZE,
                     NULL,
                     tact83000_readw,
                     NULL,
                     NULL,
                     tact83000_writew,
                     NULL,
                     dev);

    if (dev->high_bios_alias_installed) {
        mem_mapping_set_addr(&bios_high_mapping,
                             dev->bios_high_original_base,
                             dev->bios_high_original_size);
        mem_mapping_set_handler(&bios_high_mapping,
                                bios_read, bios_readw, bios_readl,
                                NULL, NULL, NULL);
        mem_mapping_set_exec(&bios_high_mapping, rom);
        dev->high_bios_alias_installed = false;
        flushmmucache();
    }

    if (dev->top_remap_enabled)
        mem_remap_top_ex_nomid(0, (uint32_t) mem_size);

    if (mem_a20_chipset) {
        mem_a20_chipset = 0;
        mem_a20_recalc();
    }

    free(dev);
}

/*
 * Allocate and register the TACT83000 chipset instance.
 *
 * Three permanent callback mappings cover conventional RAM, the upper-memory
 * hole and memory above 1 MiB.  Permanent mappings are intentional: dynamic
 * enable/disable state is selected with mem_set_mem_state(), which prevents
 * stale direct-execution pointers while the BIOS repeatedly aliases PMRAM
 * during bank detection.
 */
static void *
tact83000_init(UNUSED(const device_t *info))
{
    tact83000_t *dev = (tact83000_t *) calloc(1, sizeof(*dev));

    if (dev == NULL)
        return NULL;

    dev->bios_high_original_base = bios_high_mapping.base;
    dev->bios_high_original_size = bios_high_mapping.size;

    mem_mapping_add(&dev->conventional_mapping,
                    TACT83000_CONVENTIONAL_BASE,
                    TACT83000_CONVENTIONAL_SIZE,
                    tact83000_read_ram,
                    tact83000_read_ramw,
                    tact83000_read_raml,
                    tact83000_write_ram,
                    tact83000_write_ramw,
                    tact83000_write_raml,
                    NULL,
                    MEM_MAPPING_INTERNAL,
                    dev);

    mem_mapping_add(&dev->hole_mapping,
                    TACT83000_HOLE_BASE,
                    TACT83000_HOLE_SIZE,
                    tact83000_read_ram,
                    tact83000_read_ramw,
                    tact83000_read_raml,
                    tact83000_write_ram,
                    tact83000_write_ramw,
                    tact83000_write_raml,
                    NULL,
                    MEM_MAPPING_INTERNAL,
                    dev);

    mem_mapping_add(&dev->high_mapping,
                    TACT83000_HIGH_BASE,
                    TACT83000_HIGH_SIZE,
                    tact83000_read_ram,
                    tact83000_read_ramw,
                    tact83000_read_raml,
                    tact83000_write_ram,
                    tact83000_write_ramw,
                    tact83000_write_raml,
                    NULL,
                    MEM_MAPPING_INTERNAL,
                    dev);

    tact83000_reset(dev);

    io_sethandler(TACT83000_DATA_PORT,
                  TACT83000_IO_SIZE,
                  NULL,
                  tact83000_readw,
                  NULL,
                  NULL,
                  tact83000_writew,
                  NULL,
                  dev);

    return dev;
}

/*
 * Public 86Box device descriptor for the TACT83000 chipset.
 *
 * Only lifecycle callbacks are exposed: all runtime behaviour is reached
 * through the registered I/O and memory handlers.  The descriptor deliberately
 * has no user configuration because board RAM size and BIOS behaviour determine
 * the chipset state.
 */
const device_t tact83000_device = {
    .name          = "Texas Instruments TACT83000",
    .internal_name = "tact83000",
    .flags         = 0,
    .local         = 0,
    .init          = tact83000_init,
    .close         = tact83000_close,
    .reset         = tact83000_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = NULL
};
