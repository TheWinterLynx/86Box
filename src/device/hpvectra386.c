/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          HP Vectra 386/25 D2360 system-board resources.
 *
 * This device contains only hardware that belongs to the HP D2360 board and
 * is not part of the generic C&T CS8233 chipset model. Keeping these resources
 * here avoids introducing HP-specific policy into the common AT platform or
 * the chipset implementation.
 */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>

#include <86box/86box.h>
#include <86box/device.h>
#include <86box/io.h>
#include <86box/mem.h>
#include <86box/timer.h>
#include <86box/nvr.h>
#include <86box/machine.h>
#include <86box/plat_unused.h>

/* D2360 board-status latch read by the J.03.03 BIOS. */
#define HPVECTRA386_STATUS_PORT          0x009b
#define HPVECTRA386_25_STATUS            0xec

/* HP-owned CMOS fields and checksum range. */
#define HPVECTRA386_CMOS_MEMORY_LO       0x49
#define HPVECTRA386_CMOS_MEMORY_HI       0x4a
#define HPVECTRA386_CMOS_CHECKSUM_FIRST  0x40
#define HPVECTRA386_CMOS_CHECKSUM_LAST   0x77
#define HPVECTRA386_CMOS_CHECKSUM_HI     0x7e
#define HPVECTRA386_CMOS_CHECKSUM_LO     0x7f

/* CMOS 49h/4Ah count 64 KiB blocks installed above the first megabyte. */
#define HPVECTRA386_EXTENDED_BASE_KB     1024U
#define HPVECTRA386_MEMORY_BLOCK_KB      64U

/*
 * SETUP C.01.01 uses the legacy AT extended-memory copy at 30h/31h to decide
 * its maximum selectable value. J.03.03 leaves that pair capped at 15 MiB,
 * while the HP-specific 49h/4Ah fields retain the complete installed size.
 */
#define HPVECTRA386_CMOS_AT_EXTMEM_LO        0x30
#define HPVECTRA386_CMOS_AT_EXTMEM_HI        0x31
#define HPVECTRA386_AT_EXTMEM_LEGACY_MAX_KB  0x3c00U
#define HPVECTRA386_AT_EXTMEM_FIELD_MAX_KB   0xffffU

/* SETUP's CMOS write/read integrity-test state. */
#define HPVECTRA386_CMOS_TEST_PATTERN        0x5a
#define HPVECTRA386_READBACK_PENDING_LO      0x01
#define HPVECTRA386_READBACK_PENDING_HI      0x02

/*
 * The board device is linked to the already-created generic AT NVR device.
 * It does not own that allocation. The two state bytes are needed only while
 * SETUP C.01.01 performs its destructive 5Ah write/read test of 30h/31h.
 */
typedef struct hpvectra386_t {
    nvr_t  *nvr;
    uint8_t extmem_readback_pending;
    uint8_t extmem_write_test_active;
} hpvectra386_t;

/*
 * Write one CMOS byte only when its value changes. Using nvr_reg_write() keeps
 * the normal NVR dirty tracking and persistence behaviour intact.
 */
static void
hpvectra386_cmos_set(nvr_t *nvr, uint8_t reg, uint8_t value)
{
    if (nvr->regs[reg] != value)
        nvr_reg_write(reg, value, nvr);
}

/*
 * Observe completed writes to the legacy extended-memory bytes.
 *
 * SETUP C.01.01 writes 5Ah and immediately reads the same byte back. Once that
 * signature is seen, the compatibility read view is suspended until SETUP has
 * restored the physical pair to 3C00h and consumed the pending readbacks.
 * Normal J.03.03 POST writes such as 0000h -> 3C00h do not start this state.
 */
static void
hpvectra386_cmos_write_hook(nvr_t *nvr,
                            uint16_t reg,
                            uint8_t requested_value,
                            uint8_t effective_value,
                            void *priv)
{
    hpvectra386_t *dev = (hpvectra386_t *) priv;
    uint8_t        bit;

    if ((dev == NULL) || (nvr != dev->nvr))
        return;

    if (reg == HPVECTRA386_CMOS_AT_EXTMEM_LO)
        bit = HPVECTRA386_READBACK_PENDING_LO;
    else if (reg == HPVECTRA386_CMOS_AT_EXTMEM_HI)
        bit = HPVECTRA386_READBACK_PENDING_HI;
    else
        return;

    if (!dev->extmem_write_test_active) {
        if ((requested_value != HPVECTRA386_CMOS_TEST_PATTERN) ||
            (effective_value != requested_value))
            return;

        dev->extmem_write_test_active = 1;
    }

    dev->extmem_readback_pending |= bit;
}

/*
 * Provide a compatibility view for the unavailable SETUP C.02.00.
 *
 * Outside SETUP's write/read test, reads of CMOS 30h/31h return the complete
 * extended-memory size derived from HP CMOS 49h/4Ah whenever J.03.03 has left
 * the physical legacy pair at its 3C00h ceiling. The real bytes stored by the
 * BIOS remain unchanged, so persistent NVRAM and ROM behaviour stay original.
 */
static uint8_t
hpvectra386_cmos_read_hook(nvr_t *nvr,
                           uint16_t reg,
                           uint8_t value,
                           void *priv)
{
    hpvectra386_t *dev = (hpvectra386_t *) priv;
    uint16_t       blocks;
    uint16_t       stored_extended_kb;
    uint32_t       installed_extended_kb;
    uint8_t        bit;

    if ((dev == NULL) || (nvr != dev->nvr))
        return value;

    if (reg == HPVECTRA386_CMOS_AT_EXTMEM_LO)
        bit = HPVECTRA386_READBACK_PENDING_LO;
    else if (reg == HPVECTRA386_CMOS_AT_EXTMEM_HI)
        bit = HPVECTRA386_READBACK_PENDING_HI;
    else
        return value;

    stored_extended_kb =
        (uint16_t) nvr->regs[HPVECTRA386_CMOS_AT_EXTMEM_LO] |
        ((uint16_t) nvr->regs[HPVECTRA386_CMOS_AT_EXTMEM_HI] << 8);

    if (dev->extmem_write_test_active) {
        dev->extmem_readback_pending &= (uint8_t) ~bit;

        if ((stored_extended_kb == HPVECTRA386_AT_EXTMEM_LEGACY_MAX_KB) &&
            (dev->extmem_readback_pending == 0))
            dev->extmem_write_test_active = 0;

        return value;
    }

    /* Only replace the exact legacy ceiling produced by J.03.03. */
    if (stored_extended_kb != HPVECTRA386_AT_EXTMEM_LEGACY_MAX_KB)
        return value;

    blocks = (uint16_t) nvr->regs[HPVECTRA386_CMOS_MEMORY_LO] |
             ((uint16_t) nvr->regs[HPVECTRA386_CMOS_MEMORY_HI] << 8);

    if ((blocks == 0x0000) || (blocks == 0xffff))
        return value;

    installed_extended_kb = (uint32_t) blocks * HPVECTRA386_MEMORY_BLOCK_KB;

    if ((installed_extended_kb <= HPVECTRA386_AT_EXTMEM_LEGACY_MAX_KB) ||
        (installed_extended_kb > HPVECTRA386_AT_EXTMEM_FIELD_MAX_KB))
        return value;

    if (reg == HPVECTRA386_CMOS_AT_EXTMEM_LO)
        return (uint8_t) installed_extended_kb;

    return (uint8_t) (installed_extended_kb >> 8);
}

/*
 * BIOS J.03.03 protects the HP extended configuration with a 16-bit additive
 * checksum of CMOS 40h-77h. The sum is stored big-endian at 7Eh/7Fh.
 */
static void
hpvectra386_update_extended_checksum(nvr_t *nvr)
{
    uint16_t checksum = 0;

    for (uint16_t reg = HPVECTRA386_CMOS_CHECKSUM_FIRST;
         reg <= HPVECTRA386_CMOS_CHECKSUM_LAST;
         reg++)
        checksum = (uint16_t) (checksum + nvr->regs[reg]);

    hpvectra386_cmos_set(nvr, HPVECTRA386_CMOS_CHECKSUM_HI,
                         (uint8_t) (checksum >> 8));
    hpvectra386_cmos_set(nvr, HPVECTRA386_CMOS_CHECKSUM_LO,
                         (uint8_t) checksum);
}

/* Synchronize HP CMOS 49h/4Ah with the RAM configured in 86Box. */
static void
hpvectra386_sync_memory(hpvectra386_t *dev)
{
    uint16_t blocks = 0;

    if ((uint32_t) mem_size > HPVECTRA386_EXTENDED_BASE_KB)
        blocks = (uint16_t) (((uint32_t) mem_size - HPVECTRA386_EXTENDED_BASE_KB) /
                             HPVECTRA386_MEMORY_BLOCK_KB);

    hpvectra386_cmos_set(dev->nvr, HPVECTRA386_CMOS_MEMORY_LO,
                         (uint8_t) blocks);
    hpvectra386_cmos_set(dev->nvr, HPVECTRA386_CMOS_MEMORY_HI,
                         (uint8_t) (blocks >> 8));

    hpvectra386_update_extended_checksum(dev->nvr);
}

/* Return the fixed D2360 board-identification/status straps at port 009Bh. */
static uint8_t
hpvectra386_status_read(UNUSED(uint16_t port), UNUSED(void *priv))
{
    return HPVECTRA386_25_STATUS;
}

/* Refresh board-owned CMOS state after a machine reset. */
static void
hpvectra386_reset(void *priv)
{
    hpvectra386_t *dev = (hpvectra386_t *) priv;

    dev->extmem_readback_pending = 0;
    dev->extmem_write_test_active = 0;
    hpvectra386_sync_memory(dev);
}

/* Remove hooks and the board-owned I/O handler before releasing the device. */
static void
hpvectra386_close(void *priv)
{
    hpvectra386_t *dev = (hpvectra386_t *) priv;

    nvr_at_set_read_hook(dev->nvr, NULL, NULL);
    nvr_at_set_write_hook(dev->nvr, NULL, NULL);

    io_removehandler(HPVECTRA386_STATUS_PORT, 1,
                     hpvectra386_status_read, NULL, NULL,
                     NULL, NULL, NULL, dev);

    free(dev);
}

/* Instantiate the D2360 board extension after the generic AT NVR exists. */
static void *
hpvectra386_init(UNUSED(const device_t *info))
{
    hpvectra386_t *dev;
    nvr_t         *nvr = (nvr_t *) device_get_common_priv();

    if (nvr == NULL)
        return NULL;

    dev = (hpvectra386_t *) calloc(1, sizeof(hpvectra386_t));
    if (dev == NULL)
        return NULL;

    dev->nvr = nvr;
    nvr_at_set_read_hook(nvr, hpvectra386_cmos_read_hook, dev);
    nvr_at_set_write_hook(nvr, hpvectra386_cmos_write_hook, dev);
    hpvectra386_sync_memory(dev);

    io_sethandler(HPVECTRA386_STATUS_PORT, 1,
                  hpvectra386_status_read, NULL, NULL,
                  NULL, NULL, NULL, dev);

    return dev;
}

/* Public descriptor referenced by the HP Vectra machine initializer. */
const device_t hpvectra386_board_device = {
    .name          = "HP Vectra 386/25 System Board",
    .internal_name = "hpvectra386_board",
    .flags         = 0,
    .local         = 0,
    .init          = hpvectra386_init,
    .close         = hpvectra386_close,
    .reset         = hpvectra386_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = NULL
};
