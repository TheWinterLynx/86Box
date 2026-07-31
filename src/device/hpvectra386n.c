/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed from 1981
 *          through fairly recent system designs.
 *
 *          HP Vectra 386/20N system-board glue.
 *
 * This device groups the hardware that is specific to the HP motherboard but
 * is not part of the TACT83000 itself: the HP-visible DPU register interface,
 * switch/EEPROM port and dynamically configurable legacy I/O.  Keeping these
 * behaviours here prevents HP-specific conditions from entering the generic
 * FDC, serial, parallel, EEPROM or machine cores.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <86box/86box.h>
#include <86box/device.h>
#include <86box/timer.h>
#include <86box/io.h>
#include <86box/fdd.h>
#include <86box/fdc.h>
#include <86box/lpt.h>
#include <86box/serial.h>
#include <86box/nvr.h>
#include <86box/nmc93cxx.h>
#include <86box/video.h>

#define HPVECTRA386N_DPU_INDEX_PORT         0x002c
#define HPVECTRA386N_DPU_DATA_PORT          0x002e
#define HPVECTRA386N_BOARD_PORT             0x009b
#define HPVECTRA386N_IO_CONFIG_PORT         0x03f3

#define HPVECTRA386N_EEPROM_CS              0x80
#define HPVECTRA386N_EEPROM_DI_DO           0x10
#define HPVECTRA386N_EEPROM_INHIBIT         0x08
#define HPVECTRA386N_EEPROM_SK              0x04
#define HPVECTRA386N_EEPROM_CONTROL_MASK    \
    (HPVECTRA386N_EEPROM_CS | HPVECTRA386N_EEPROM_DI_DO | \
     HPVECTRA386N_EEPROM_SK)

/*
 * Port 009Bh combines board-switch inputs with the serial EEPROM signals.
 * The documented normal switch positions read high. Bit 3 is instead a
 * writable EEPROM-inhibit latch, and bit 4 is replaced by EEPROM DO/READY.
 */
#define HPVECTRA386N_BOARD_INPUTS_DEFAULT   0xf7

/*
 * D2480 tests bit 0 of port 009Bh before entering the HP-specific shadow
 * procedure for the embedded Video Seven/HT208 ROM. The input follows the
 * physical SW1/3 state: high while onboard VGA is enabled and low when an
 * external display adapter is selected.
 */
#define HPVECTRA386N_BOARD_INTERNAL_VGA_ENABLED 0x01

#define HPVECTRA386N_DPU_REG_COUNT          256U
#define HPVECTRA386N_DPU_REG_MASK           (HPVECTRA386N_DPU_REG_COUNT - 1U)
#define HPVECTRA386N_DPU_MODEL_REG          0x01
#define HPVECTRA386N_DPU_20N_ID             0xcc00
#define HPVECTRA386N_DPU_PAGE_DATA_REG      0x04
#define HPVECTRA386N_DPU_PAGE_DATA_INV_MASK 0x0003
#define HPVECTRA386N_DPU_STATUS_REG         0x06
#define HPVECTRA386N_DPU_READY              0x0001

#define HPVECTRA386N_EEPROM_COMMAND_BITS    9U
#define HPVECTRA386N_EEPROM_READ_MASK       0x01c0U
#define HPVECTRA386N_EEPROM_READ_OPCODE     0x0180U
#define HPVECTRA386N_EEPROM_ADDRESS_MASK    0x003fU
#define HPVECTRA386N_EEPROM_WORDS           64U

#define HPVECTRA386N_EEPROM_FILENAME \
    "nmc93cxx_eeprom_hpvectra386n.nvr"

typedef struct hpvectra386n_board_t {
    uint16_t          dpu_index;
    uint16_t          dpu_regs[HPVECTRA386N_DPU_REG_COUNT];

    nmc93cxx_eeprom_t *eeprom;
    uint16_t          eeprom_default[HPVECTRA386N_EEPROM_WORDS];
    uint16_t          eeprom_command;
    uint8_t           eeprom_command_bits;
    uint8_t           eeprom_control;
    bool              eeprom_inhibit;
    bool              eeprom_prev_cs;
    bool              eeprom_prev_sk;

    /*
     * D2480 samples the READ dummy bit while SK is still high and expects D15
     * after lowering SK. The generic NMC93Cxx model advances on the next
     * rising edge, so this bridge presents the word with the phase used by the
     * HP board without changing the generic EEPROM device.
     */
    uint16_t          eeprom_read_word;
    uint8_t           eeprom_read_phase;
    bool              eeprom_read_active;

    /* On-board FDC, UARTs and LPT controlled through port 03F3h. */
    fdc_t             *fdc;
    serial_t          *com1;
    serial_t          *com2;
    lpt_t             *lpt1;
    pc_timer_t         io_apply_timer;
    uint8_t            io_config;
    uint8_t            io_pending_config;
    uint8_t            old_com1_enabled;
    uint8_t            old_com2_enabled;
    uint8_t            old_lpt1_enabled;
} hpvectra386n_board_t;

static const uint8_t hpvectra386n_serial_presence[8] = {
    0x0c, 0x04, 0x08, 0x00, 0x0c, 0x08, 0x04, 0x00
};

/*
 * Initialize the small set of DPU registers observable by the HP BIOS.
 *
 * D2480 uses register 01h to distinguish the 386/20N board and polls register
 * 06h for operation completion.  The remaining DPU datapath is outside the
 * current BIOS-visible requirements, so it starts cleared while these two
 * identification/status values are supplied explicitly.
 */
static void
hpvectra386n_seed_dpu(hpvectra386n_board_t *dev)
{
    memset(dev->dpu_regs, 0, sizeof(dev->dpu_regs));

    /* D2480 identifies the 386/20N from the high byte of DPU register 01h. */
    dev->dpu_regs[HPVECTRA386N_DPU_MODEL_REG] = HPVECTRA386N_DPU_20N_ID;

    /* The emulated board operation completes immediately. */
    dev->dpu_regs[HPVECTRA386N_DPU_STATUS_REG] = HPVECTRA386N_DPU_READY;
}

/*
 * Handle 16-bit reads from the DPU index/data port pair.
 *
 * The board exposes an indexed register file at 002Ch/002Eh.  Register 06h must
 * always report READY because modeled operations complete synchronously, and
 * register 04h returns its two page-data bits active-low as observed in the HP
 * BIOS.  Implementing these readback rules avoids faking results elsewhere in
 * the CPU or chipset core.
 */
static uint16_t
hpvectra386n_dpu_readw(uint16_t port, void *priv)
{
    hpvectra386n_board_t *dev = (hpvectra386n_board_t *) priv;

    if (port == HPVECTRA386N_DPU_INDEX_PORT)
        return dev->dpu_index;

    if (port == HPVECTRA386N_DPU_DATA_PORT) {
        const uint16_t reg = dev->dpu_index & HPVECTRA386N_DPU_REG_MASK;
        uint16_t value     = dev->dpu_regs[reg];

        if (reg == HPVECTRA386N_DPU_STATUS_REG)
            value |= HPVECTRA386N_DPU_READY;

        /* D2480 expects bits 1:0 of DPU register 04h active-low on readback. */
        if (reg == HPVECTRA386N_DPU_PAGE_DATA_REG) {
            value = (value & ~HPVECTRA386N_DPU_PAGE_DATA_INV_MASK) |
                    ((~value) & HPVECTRA386N_DPU_PAGE_DATA_INV_MASK);
        }

        return value;
    }

    return 0xffff;
}

/*
 * Handle 16-bit writes to the DPU index/data port pair.
 *
 * Most DPU registers only need storage semantics for firmware compatibility.
 * READY is forced in register 06h after writes because the emulation has no
 * deferred DPU operation whose completion would legitimately clear that bit.
 */
static void
hpvectra386n_dpu_writew(uint16_t port, uint16_t value, void *priv)
{
    hpvectra386n_board_t *dev = (hpvectra386n_board_t *) priv;

    if (port == HPVECTRA386N_DPU_INDEX_PORT) {
        dev->dpu_index = value;
        return;
    }

    if (port == HPVECTRA386N_DPU_DATA_PORT) {
        const uint16_t reg = dev->dpu_index & HPVECTRA386N_DPU_REG_MASK;

        dev->dpu_regs[reg] = (reg == HPVECTRA386N_DPU_STATUS_REG) ?
                                 (value | HPVECTRA386N_DPU_READY) : value;
    }
}

/*
 * Read the HP board-status and Microwire EEPROM port at 009Bh.
 *
 * This port multiplexes fixed switch inputs, the writable inhibit latch and
 * EEPROM DO.  A narrow phase bridge is applied only during READ commands
 * because D2480 samples the dummy bit and D15 one half-cycle earlier than the
 * generic NMC93Cxx device model; keeping the workaround here preserves the
 * reusable EEPROM implementation for all other machines.
 */
static uint8_t
hpvectra386n_board_read(uint16_t port, void *priv)
{
    hpvectra386n_board_t *dev = (hpvectra386n_board_t *) priv;
    uint8_t value             = HPVECTRA386N_BOARD_INPUTS_DEFAULT;
    bool eeprom_do;

    (void) port;

    /*
     * Emulate both effects of SW1/3 consistently. The machine initializer
     * already omits the HT208 device when external video is selected; this
     * input tells D2480 to skip the embedded-video ROM shadow procedure too.
     */
    if (gfxcard[0] != VID_INTERNAL)
        value &= (uint8_t) ~HPVECTRA386N_BOARD_INTERNAL_VGA_ENABLED;

    if (dev->eeprom_inhibit)
        value |= HPVECTRA386N_EEPROM_INHIBIT;

    eeprom_do = nmc93cxx_eeprom_read(dev->eeprom);

    /*
     * D2480 performs one ignored read, then samples a zero dummy bit and D15
     * through D0, followed by one final ignored read. Override only phases
     * 1-17; the generic EEPROM still owns commands, timing and persistence.
     */
    if (dev->eeprom_read_active && !dev->eeprom_inhibit &&
        (dev->eeprom_control & HPVECTRA386N_EEPROM_CS) &&
        (dev->eeprom_read_phase <= 18U)) {
        const uint8_t phase = dev->eeprom_read_phase++;

        if (phase == 1U)
            eeprom_do = false;
        else if ((phase >= 2U) && (phase <= 17U))
            eeprom_do = (dev->eeprom_read_word >> (17U - phase)) & 1U;
    }

    value &= (uint8_t) ~HPVECTRA386N_EEPROM_DI_DO;
    if (eeprom_do)
        value |= HPVECTRA386N_EEPROM_DI_DO;

    return value;
}

/*
 * Drive the board latch and Microwire EEPROM control lines at port 009Bh.
 *
 * The function forwards CS, SK and DI to the generic EEPROM, honors the HP
 * board-level inhibit gate, and captures the nine-bit READ command so the
 * read-phase bridge knows which stored word to present.  Command execution and
 * persistence remain owned by the generic EEPROM device.
 */
static void
hpvectra386n_board_write(uint16_t port, uint8_t value, void *priv)
{
    hpvectra386n_board_t *dev = (hpvectra386n_board_t *) priv;
    const bool cs = (value & HPVECTRA386N_EEPROM_CS) != 0;
    const bool sk = (value & HPVECTRA386N_EEPROM_SK) != 0;
    const bool di = (value & HPVECTRA386N_EEPROM_DI_DO) != 0;

    (void) port;

    dev->eeprom_inhibit = (value & HPVECTRA386N_EEPROM_INHIBIT) != 0;
    dev->eeprom_control = value & HPVECTRA386N_EEPROM_CONTROL_MASK;

    if (!dev->eeprom_prev_cs && cs) {
        dev->eeprom_command       = 0;
        dev->eeprom_command_bits  = 0;
        dev->eeprom_read_word     = 0xffffU;
        dev->eeprom_read_phase    = 0;
        dev->eeprom_read_active   = false;
    }

    /* Capture only the nine command bits needed to recognize READ. */
    if (cs && !dev->eeprom_prev_sk && sk &&
        (dev->eeprom_command_bits < HPVECTRA386N_EEPROM_COMMAND_BITS)) {
        dev->eeprom_command =
            (uint16_t) ((dev->eeprom_command << 1) | (di ? 1U : 0U));
        dev->eeprom_command_bits++;

        if ((dev->eeprom_command_bits == HPVECTRA386N_EEPROM_COMMAND_BITS) &&
            ((dev->eeprom_command & HPVECTRA386N_EEPROM_READ_MASK) ==
             HPVECTRA386N_EEPROM_READ_OPCODE)) {
            const uint16_t *contents = nmc93cxx_eeprom_data(dev->eeprom);
            const uint8_t address =
                (uint8_t) (dev->eeprom_command &
                           HPVECTRA386N_EEPROM_ADDRESS_MASK);

            dev->eeprom_read_word   = contents[address];
            dev->eeprom_read_phase  = 0;
            dev->eeprom_read_active = true;
        }
    }

    /* Bit 3 gates all Microwire outputs at board level. */
    if (dev->eeprom_inhibit)
        nmc93cxx_eeprom_write(dev->eeprom, false, false, false);
    else
        nmc93cxx_eeprom_write(dev->eeprom, cs, sk, di);

    if (dev->eeprom_prev_cs && !cs) {
        dev->eeprom_read_active = false;
        dev->eeprom_read_phase  = 0;
    }

    dev->eeprom_prev_cs = cs;
    dev->eeprom_prev_sk = sk;
}

/*
 * Apply the pending motherboard I/O configuration selected through port 03F3h.
 *
 * D2480 can hide or relocate the onboard FDC, two UARTs and LPT port.  These are
 * real device instances rather than hard-coded port responses, so applying a
 * new value removes their old handlers and installs the requested addresses
 * and IRQs.  This routine runs from a zero-delay timer because 03F3h overlaps
 * the FDC range and mutating the handler list inside the active OUT traversal
 * is unsafe in 86Box.
 */
static void
hpvectra386n_apply_io_config(void *priv)
{
    hpvectra386n_board_t *dev = (hpvectra386n_board_t *) priv;
    const uint8_t value       = dev->io_pending_config;
    const uint8_t serial_mask =
        hpvectra386n_serial_presence[(value >> 2) & 0x07U];
    uint16_t lpt_address = 0;

    if (value == dev->io_config)
        return;

    /*
     * This callback runs after OUT 03F3h has completed. Port 03F3h overlaps
     * the FDC range, so changing handlers during the active I/O traversal is
     * unsafe.
     */
    fdc_remove(dev->fdc);
    if (!(value & 0x40U))
        fdc_set_base(dev->fdc, FDC_PRIMARY_ADDR);

    serial_remove(dev->com1);
    if (serial_mask & 0x08U)
        serial_setup(dev->com1, COM1_ADDR, COM1_IRQ);

    serial_remove(dev->com2);
    if (serial_mask & 0x04U)
        serial_setup(dev->com2, COM2_ADDR, COM2_IRQ);

    lpt_port_remove(dev->lpt1);
    switch (value & 0x03U) {
        case 0:
            lpt_address = LPT1_ADDR;
            break;
        case 1:
            lpt_address = LPT_MDA_ADDR;
            break;
        case 2:
            lpt_address = LPT2_ADDR;
            break;
        default:
            break;
    }

    if (lpt_address != 0) {
        lpt_port_setup(dev->lpt1, lpt_address);
        lpt_port_irq(dev->lpt1,
                     (lpt_address == LPT2_ADDR) ? LPT2_IRQ : LPT1_IRQ);
    }

    dev->io_config = value;
}

/*
 * Latch a new 03F3h configuration byte and schedule its deferred application.
 *
 * The write callback intentionally performs no immediate handler changes.  A
 * zero-delay timer moves the actual reconfiguration beyond the current I/O
 * dispatch, preventing iterator invalidation while remaining instantaneous
 * from the guest's point of view.
 */
static void
hpvectra386n_io_config_write(uint16_t port, uint8_t value, void *priv)
{
    hpvectra386n_board_t *dev = (hpvectra386n_board_t *) priv;

    (void) port;

    dev->io_pending_config = value;
    timer_set_delay_u64(&dev->io_apply_timer, 0);
}

/*
 * Restore the global serial/LPT enable flags saved before board creation.
 *
 * The motherboard devices must be instantiated even when the user's generic
 * port settings are disabled, so initialization temporarily enables their host
 * slots.  Restoring the previous flags on failure or close prevents the HP
 * machine from changing configuration seen by later machine instances.
 */
static void
hpvectra386n_restore_host_io_flags(hpvectra386n_board_t *dev)
{
    com_ports[0].enabled = dev->old_com1_enabled;
    com_ports[1].enabled = dev->old_com2_enabled;
    lpt_ports[0].enabled = dev->old_lpt1_enabled;
}

/*
 * Create the configurable onboard FDC, UART and parallel-port devices.
 *
 * These peripherals belong to the HP system board and cannot be represented by
 * the usual fixed machine-table FDC fields because the BIOS controls their
 * visibility through 03F3h.  The function creates dedicated device instances,
 * installs an output-only overlay on the shared FDC port and applies the
 * hardware power-on configuration.
 */
static int
hpvectra386n_init_onboard_io(hpvectra386n_board_t *dev)
{
    /* These are motherboard devices; port 03F3h controls their visibility. */
    dev->old_com1_enabled = com_ports[0].enabled;
    dev->old_com2_enabled = com_ports[1].enabled;
    dev->old_lpt1_enabled = lpt_ports[0].enabled;

    com_ports[0].enabled = 1;
    com_ports[1].enabled = 1;
    lpt_ports[0].enabled = 1;

    serial_set_next_inst(0);
    lpt_set_next_inst(0);

    dev->fdc  = (fdc_t *) device_add(&fdc_at_device);
    dev->com1 = (serial_t *) device_add_inst(&ns16450_device, 1);
    dev->com2 = (serial_t *) device_add_inst(&ns16450_device, 2);
    dev->lpt1 = (lpt_t *) device_add_inst(&lpt_port_device, 1);

    if ((dev->fdc == NULL) || (dev->com1 == NULL) ||
        (dev->com2 == NULL) || (dev->lpt1 == NULL)) {
        hpvectra386n_restore_host_io_flags(dev);
        return 0;
    }

    timer_add(&dev->io_apply_timer, hpvectra386n_apply_io_config, dev, 0);

    /* Output-only overlay; FDC remains the owner of reads at 03F3h. */
    io_sethandler(HPVECTRA386N_IO_CONFIG_PORT, 1,
                  NULL, NULL, NULL,
                  hpvectra386n_io_config_write, NULL, NULL,
                  dev);

    dev->io_config         = 0xffU;
    dev->io_pending_config = 0x00U;
    hpvectra386n_apply_io_config(dev);

    return 1;
}

/*
 * Reset volatile HP board state without erasing persistent EEPROM contents.
 *
 * DPU registers, Microwire line/phase tracking and I/O configuration latches
 * return to power-on values.  The generic EEPROM remains allocated and retains
 * its NVR-backed data, matching a hardware reset that does not remove battery
 * power from configuration storage.
 */
static void
hpvectra386n_board_reset(void *priv)
{
    hpvectra386n_board_t *dev = (hpvectra386n_board_t *) priv;

    timer_disable(&dev->io_apply_timer);

    dev->dpu_index             = 0;
    dev->eeprom_command        = 0;
    dev->eeprom_command_bits   = 0;
    dev->eeprom_control        = 0;
    dev->eeprom_inhibit        = false;
    dev->eeprom_prev_cs        = false;
    dev->eeprom_prev_sk        = false;
    dev->eeprom_read_word      = 0xffffU;
    dev->eeprom_read_phase     = 0;
    dev->eeprom_read_active    = false;
    dev->io_config             = 0xffU;
    dev->io_pending_config     = 0x00U;

    hpvectra386n_seed_dpu(dev);
    hpvectra386n_apply_io_config(dev);

    /* Deassert Microwire control lines without changing stored data. */
    nmc93cxx_eeprom_write(dev->eeprom, false, false, false);
}

/*
 * Unregister the HP board's private handlers and release its state.
 *
 * Port overlays and DPU/EEPROM handlers are installed directly by this device,
 * so they must be removed explicitly.  The function also cancels deferred I/O
 * work and restores global COM/LPT enable flags to keep subsequent machine
 * sessions isolated.
 */
static void
hpvectra386n_board_close(void *priv)
{
    hpvectra386n_board_t *dev = (hpvectra386n_board_t *) priv;

    if (dev == NULL)
        return;

    timer_disable(&dev->io_apply_timer);

    io_removehandler(HPVECTRA386N_IO_CONFIG_PORT, 1,
                     NULL, NULL, NULL,
                     hpvectra386n_io_config_write, NULL, NULL,
                     dev);

    io_removehandler(HPVECTRA386N_DPU_INDEX_PORT, 4,
                     NULL, hpvectra386n_dpu_readw, NULL,
                     NULL, hpvectra386n_dpu_writew, NULL,
                     dev);

    io_removehandler(HPVECTRA386N_BOARD_PORT, 1,
                     hpvectra386n_board_read, NULL, NULL,
                     hpvectra386n_board_write, NULL, NULL,
                     dev);

    hpvectra386n_restore_host_io_flags(dev);
    free(dev);
}

/*
 * Allocate and assemble the HP Vectra 386/20N system-board device.
 *
 * Initialization creates the persistent 93C46 EEPROM, instantiates the four
 * configurable legacy-I/O devices, registers DPU and board-latch ports and then
 * performs a board reset.  Keeping these HP-specific functions in one device
 * avoids machine-wide hacks and leaves the generic 86Box peripherals reusable.
 */
static void *
hpvectra386n_board_init(const device_t *info)
{
    hpvectra386n_board_t *dev;
    nmc93cxx_eeprom_params_t params = { 0 };

    (void) info;

    dev = (hpvectra386n_board_t *) calloc(1, sizeof(*dev));
    if (dev == NULL)
        return NULL;

    memset(dev->eeprom_default, 0xff, sizeof(dev->eeprom_default));

    params.type            = NMC_93C46_x16_64;
    params.filename        = HPVECTRA386N_EEPROM_FILENAME;
    params.default_content = dev->eeprom_default;

    dev->eeprom = (nmc93cxx_eeprom_t *)
        device_add_params(&nmc93cxx_device, &params);
    if (dev->eeprom == NULL) {
        free(dev);
        return NULL;
    }

    if (!hpvectra386n_init_onboard_io(dev)) {
        free(dev);
        return NULL;
    }

    io_sethandler(HPVECTRA386N_DPU_INDEX_PORT, 4,
                  NULL, hpvectra386n_dpu_readw, NULL,
                  NULL, hpvectra386n_dpu_writew, NULL,
                  dev);

    io_sethandler(HPVECTRA386N_BOARD_PORT, 1,
                  hpvectra386n_board_read, NULL, NULL,
                  hpvectra386n_board_write, NULL, NULL,
                  dev);

    hpvectra386n_board_reset(dev);
    return dev;
}

/*
 * Public 86Box descriptor for the HP Vectra 386/20N motherboard glue device.
 *
 * The device owns only board-specific lifecycle and I/O registration.  The
 * actual floppy, UART, LPT and EEPROM implementations remain standard 86Box
 * child devices created by hpvectra386n_board_init().
 */
const device_t hpvectra386n_board_device = {
    .name          = "HP Vectra 386/20N System Board",
    .internal_name = "hpvectra386n_board",
    .flags         = 0,
    .local         = 0,
    .init          = hpvectra386n_board_init,
    .close         = hpvectra386n_board_close,
    .reset         = hpvectra386n_board_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = NULL
};